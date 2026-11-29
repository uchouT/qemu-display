//! RDPEUSB requests awaiting their completion.

use std::collections::HashMap;
use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll};

use anyhow::Context as _;
use futures_util::stream::{FuturesUnordered, StreamExt as _};
use ironrdp_server::{CompletionFut, PendingHandle, PendingRequest, UsbRequestCompletion};
use usbredir_proto::Endpoint;

use super::interrupt_in::InterruptInContext;
use super::transfer::ResponseContext;

/// RDPEUSB requests that have been submitted and have not ended yet.
///
/// The collection tracks request lifetime; what a request is *for* rides with
/// it as a [`Purpose`] and is never interpreted here. Only the per-purpose
/// index needed to reach a request while it is unfinished lives alongside the
/// futures, and [`DataInFlight::completed`] is the only place that removes from
/// one. Every index follows the same rule: submission inserts, cancellation
/// touches nothing, completion removes.
///
/// - `pending_ctx`: usbredir matches responses to requests by ID, so a data
///   packet's entry is what a `CancelDataPacket` naming that ID looks up.
/// - `interrupt_in`: an interrupt receiving stream has no guest packet ID, so
///   its requests are reached by endpoint, which is what stopping a stream
///   names.
///
/// Dropping the collection abandons every outstanding request: each wrapped
/// [`CompletionFut`] requests cancellation while the device channel is open.
pub(super) struct DataInFlight {
    futures: FuturesUnordered<DataArrivedFut>,
    pending_ctx: HashMap<u64, PendingContext>,
    interrupt_in: HashMap<Endpoint, HashMap<RequestToken, PendingHandle>>,
    next_token: u64,
}

/// Identifies one request within [`DataInFlight`].
///
/// Unrelated to any usbredir packet ID: it exists from submission on, for
/// every request, so a completion can find its own index entry. The facade's
/// [`PendingHandle`] cannot serve as that key, as it exposes no identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct RequestToken(u64);

/// Carries a request's purpose alongside its completion future.
///
/// [`CompletionFut`] does not identify its own request, and the purpose has to
/// stay available on the failure path too: a request that ends without a
/// completion may still owe QEMU a response. Riding with the future also makes
/// it impossible to pair a completion with another request's purpose.
struct DataArrivedFut {
    inner: CompletionFut,
    token: RequestToken,
    /// Taken when the request ends, so the future yields at most once.
    purpose: Option<Purpose>,
}

/// Request state that is only usable while the request is unfinished.
struct PendingContext {
    /// Requests cancellation without consuming the entry: a cancelled packet
    /// is still answered by its normal completion.
    handle: PendingHandle,
}

/// Why a request was submitted, and therefore how its completion is handled.
///
/// Each payload belongs to the module that gives it meaning; this enum only
/// names the kinds, and reads no more of a payload than the index for that kind
/// needs.
pub(super) enum Purpose {
    /// A usbredir data packet whose ID still owes QEMU a response.
    Data(ResponseContext),
    /// One poll of an interrupt receiving stream.
    InterruptIn(InterruptInContext),
}

/// A request that ended, with everything needed to dispatch it.
pub(super) struct Completed {
    pub(super) purpose: Purpose,
    pub(super) result: anyhow::Result<UsbRequestCompletion>,
}

impl Future for DataArrivedFut {
    type Output = (RequestToken, Purpose, anyhow::Result<UsbRequestCompletion>);

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // `CompletionFut` is `Unpin`, so the inner future needs no projection.
        let this = self.get_mut();
        Pin::new(&mut this.inner).poll(cx).map(|result| {
            // `FuturesUnordered` drops a future as soon as it is ready, and
            // nothing else polls one, so the purpose is always still here.
            let purpose = this
                .purpose
                .take()
                .expect("usbredir request future polled after completion");
            (
                this.token,
                purpose,
                result.context("await usb request completion"),
            )
        })
    }
}

impl DataInFlight {
    pub(super) fn new() -> Self {
        Self {
            futures: FuturesUnordered::new(),
            pending_ctx: HashMap::new(),
            interrupt_in: HashMap::new(),
            next_token: 0,
        }
    }

    /// Tracks a submitted request until it ends.
    ///
    /// The match selects the index a purpose is reachable through; it never
    /// decides what the request does. Indexing runs before the future is
    /// stored, so a rejected request leaves nothing behind: a reused packet ID
    /// is a peer protocol violation, and overwriting the entry would silently
    /// drop the response the first one is owed.
    pub(super) fn push(&mut self, pending: PendingRequest, purpose: Purpose) -> anyhow::Result<()> {
        let token = RequestToken(self.next_token);

        match &purpose {
            Purpose::Data(ctx) => {
                let usbredir_id = ctx.usbredir_id;
                anyhow::ensure!(
                    !self.pending_ctx.contains_key(&usbredir_id),
                    "usbredir data packet {usbredir_id} is already in flight"
                );

                let handle = pending.pending_handle();
                self.pending_ctx
                    .insert(usbredir_id, PendingContext { handle });
            }
            Purpose::InterruptIn(ctx) => {
                self.interrupt_in
                    .entry(ctx.endpoint)
                    .or_default()
                    .insert(token, pending.pending_handle());
            }
        }

        self.next_token += 1;
        self.futures.push(DataArrivedFut {
            inner: pending.wait(),
            token,
            purpose: Some(purpose),
        });
        Ok(())
    }

    /// Requests cancellation of a pending usbredir data packet.
    ///
    /// Cancellation is advisory: the request stays in flight and its completion
    /// still produces the response, which may report success. Cancelling an
    /// unknown ID is a no-op, as usbredir requires.
    pub(super) fn cancel(&self, usbredir_id: u64) {
        let Some(ctx) = self.pending_ctx.get(&usbredir_id) else {
            tracing::trace!(
                usbredir_id,
                "Ignored cancellation for an unknown or completed usbredir packet"
            );
            return;
        };

        ctx.handle.cancel();
        tracing::trace!(usbredir_id, "Requested RDPEUSB transfer cancellation");
    }

    /// Requests cancellation of every interrupt receiving request on
    /// `endpoint`.
    ///
    /// As with [`Self::cancel`], the requests stay in flight until their
    /// completions arrive.
    pub(super) fn cancel_interrupt_in(&self, endpoint: Endpoint) {
        let Some(requests) = self.interrupt_in.get(&endpoint) else {
            return;
        };

        requests.values().for_each(PendingHandle::cancel);
        tracing::trace!(
            ?endpoint,
            count = requests.len(),
            "Requested RDPEUSB interrupt transfer cancellation"
        );
    }

    /// Waits for the next request to end and releases its pending state.
    pub(super) async fn completed(&mut self) -> anyhow::Result<Completed> {
        loop {
            let arrived = self.futures.next().await;
            match arrived {
                Some((token, purpose, result)) => return self.release(token, purpose, result),
                // An empty `FuturesUnordered` resolves immediately. Hold the
                // branch instead of spinning the session loop.
                None => std::future::pending::<()>().await,
            }
        }
    }

    /// Cancel-safety: [`FuturesUnordered`] only removes a future once it
    /// yields, so this must stay synchronous. An await between the yield and
    /// the response would let [`DataInFlight::completed`] be dropped after the
    /// completion has left the collection, losing a response QEMU is waiting
    /// for.
    fn release(
        &mut self,
        token: RequestToken,
        purpose: Purpose,
        result: anyhow::Result<UsbRequestCompletion>,
    ) -> anyhow::Result<Completed> {
        match &purpose {
            Purpose::Data(ctx) => {
                let usbredir_id = ctx.usbredir_id;
                self.pending_ctx.remove(&usbredir_id).with_context(|| {
                    format!(
                        "usbredir data packet {usbredir_id} completed without a pending context"
                    )
                })?;
            }
            Purpose::InterruptIn(ctx) => {
                let endpoint = ctx.endpoint;
                let requests = self.interrupt_in.get_mut(&endpoint);
                requests
                    .and_then(|requests| requests.remove(&token))
                    .with_context(|| {
                        format!(
                            "interrupt transfer on {endpoint:?} completed without a pending entry"
                        )
                    })?;
                if self
                    .interrupt_in
                    .get(&endpoint)
                    .is_some_and(HashMap::is_empty)
                {
                    self.interrupt_in.remove(&endpoint);
                }
            }
        }

        Ok(Completed { purpose, result })
    }
}
