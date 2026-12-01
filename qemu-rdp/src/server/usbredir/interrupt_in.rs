//! usbredir interrupt receiving: host-driven polling of interrupt IN endpoints.
//!
//! Unlike every other transfer, interrupt IN data is not requested by the
//! guest packet by packet. The guest starts and stops a stream per endpoint,
//! and this bridge, as the usbredir host, keeps requests outstanding on the
//! endpoint and pushes each completion to QEMU unsolicited.
//!
//! Ref: usbredir protocol v0.7, `usb_redir_start_interrupt_receiving`,
//! `usb_redir_interrupt_receiving_status` and `usb_redir_interrupt_packet`;
//! usbredirhost (`usbredirhost/usbredirhost.c`) for the host-side behavior.

use std::collections::HashMap;

use anyhow::Context as _;
use bytes::Bytes;
use ironrdp_server::{UsbDeviceHandle, UsbRequestCompletion};
use ironrdp_usb::{
    endpoint::EndpointAddress,
    transfer::{InterruptTransferRequest, UsbError},
};
use usbredir_proto::{Endpoint, Packet, Status};

use super::bridge::usbredir_status;
use super::data_inflight::{DataInFlight, Purpose};
use super::device::ActiveDevice;

/// Requests kept outstanding per receiving endpoint.
///
/// The same number usbredirhost queues (`INTERRUPT_TRANSFER_COUNT`), each
/// resubmitted as soon as it completes. Over RDPEUSB a resubmission also costs
/// a network round trip, during which the other queued requests keep the
/// endpoint polled.
///
/// QEMU does not reorder interrupt packets, so queueing more than one request
/// relies on their completions arriving in submission order: USB completes the
/// transfers of a pipe in order, a conforming client reports them in that
/// order, and the facade keeps the order it receives them in (see the
/// completion order of [`UsbDeviceHandle`]).
const OUTSTANDING_REQUESTS: usize = 5;

/// What an interrupt receiving request was submitted for.
#[derive(Clone, Copy)]
pub(super) struct InterruptInContext {
    pub(super) endpoint: Endpoint,
    /// The stream the request was submitted for.
    epoch: u64,
}

/// The interrupt receiving streams QEMU has started.
pub(super) struct InterruptIn {
    /// Running streams only: a stopped stream has no entry.
    streams: HashMap<Endpoint, Stream>,
    /// Epoch of the next stream started on any endpoint. Shared across
    /// endpoints because a stopped stream leaves no entry to count from.
    next_epoch: u64,
}

struct Stream {
    /// Identifies this stream among every stream started on the endpoint.
    ///
    /// A request outlives the stream it was submitted for: Linux HID starts,
    /// stops and restarts a stream within milliseconds while probing, so the
    /// cancelled requests of one stream routinely complete under the next.
    /// Their status cannot tell them apart either, since a client may report a
    /// cancellation as a plain error. Only a request of the current epoch
    /// belongs to the stream.
    epoch: u64,
    /// usbredir header ID of the next packet pushed to QEMU. Pushed packets
    /// answer no guest packet, so usbredir numbers them from zero per stream.
    next_packet_id: u64,
    /// Length of every request, the endpoint's packet size at start.
    length: u16,
    /// The interface the endpoint belonged to at start.
    interface: u8,
}

impl Stream {
    /// Pushes one poll result to QEMU as the stream's next packet.
    ///
    /// The header length is the length of `data`: for an IN endpoint usbredir
    /// carries exactly the bytes received. `data` must fit the endpoint's
    /// packet size, which is at most a `u16`.
    fn push(&mut self, endpoint: Endpoint, status: Status, data: Bytes, out: &mut Vec<Packet>) {
        let length = u16::try_from(data.len())
            .expect("interrupt IN data is bounded by the endpoint's u16 packet size");
        out.push(Packet::interrupt_packet(
            self.next_packet_id,
            endpoint,
            status,
            length,
            data,
        ));
        self.next_packet_id = self.next_packet_id.wrapping_add(1);
    }
}

impl InterruptIn {
    pub(super) fn new() -> Self {
        Self {
            streams: HashMap::new(),
            next_epoch: 0,
        }
    }

    /// Starts polling `endpoint` on QEMU's behalf.
    ///
    /// A start for a stream that is already running answers `Inval`, as
    /// usbredirhost does. Every other failure answers `Stall`, also as
    /// usbredirhost does: QEMU marks the stream started when it sends the
    /// request and only clears that on a `Stall`, so any other status would
    /// leave the endpoint without a stream for the rest of the session, while
    /// after a `Stall` QEMU sends a new start and a transient failure recovers.
    pub(super) async fn start(
        &mut self,
        usb: &UsbDeviceHandle,
        device: &ActiveDevice,
        inflight: &mut DataInFlight,
        id: u64,
        endpoint: Endpoint,
        out: &mut Vec<Packet>,
    ) -> anyhow::Result<()> {
        if self.streams.contains_key(&endpoint) {
            tracing::warn!(
                id,
                ?endpoint,
                "Rejected a start for a running interrupt stream"
            );
            out.push(Packet::interrupt_receiving_status(
                id,
                Status::Inval,
                endpoint,
            ));
            return Ok(());
        }

        // A zero packet size would make every request complete at once and
        // the stream spin.
        let Some(info) = device
            .interrupt_in_endpoint(endpoint)
            .filter(|info| info.max_packet_size != 0)
        else {
            tracing::warn!(
                id,
                ?endpoint,
                "Rejected interrupt receiving on an endpoint that is not a usable interrupt IN endpoint"
            );
            out.push(Packet::interrupt_receiving_status(
                id,
                Status::Stall,
                endpoint,
            ));
            return Ok(());
        };

        let epoch = self.next_epoch;
        self.next_epoch += 1;
        self.streams.insert(
            endpoint,
            Stream {
                epoch,
                next_packet_id: 0,
                length: info.max_packet_size,
                interface: info.interface,
            },
        );

        let ctx = InterruptInContext { endpoint, epoch };
        if let Err(error) = submit(
            usb,
            inflight,
            ctx,
            info.max_packet_size,
            OUTSTANDING_REQUESTS,
        )
        .await
        {
            tracing::warn!(id, ?endpoint, error = %format_args!("{error:#}"), "Failed to start interrupt receiving");
            self.fail(inflight, id, endpoint, out);
            return Ok(());
        }

        tracing::debug!(?endpoint, "Started interrupt receiving");
        out.push(Packet::interrupt_receiving_status(
            id,
            Status::Success,
            endpoint,
        ));
        Ok(())
    }

    /// Stops polling `endpoint` at QEMU's request.
    ///
    /// The cancelled requests still complete later, and are dropped then as
    /// belonging to a stream that no longer runs. Stopping a stream that is
    /// not running is not an error.
    pub(super) fn stop(
        &mut self,
        inflight: &DataInFlight,
        id: u64,
        endpoint: Endpoint,
        out: &mut Vec<Packet>,
    ) {
        self.halt(inflight, endpoint);
        out.push(Packet::interrupt_receiving_status(
            id,
            Status::Success,
            endpoint,
        ));
    }

    /// Stops every stream, ahead of a configuration change or a reset.
    ///
    /// With `notify`, each stopped stream is reported as stalled.
    pub(super) fn stop_all(
        &mut self,
        inflight: &DataInFlight,
        notify: bool,
        out: &mut Vec<Packet>,
    ) {
        for (endpoint, _) in self.streams.drain() {
            inflight.cancel_interrupt_in(endpoint);
            if notify {
                out.push(Packet::interrupt_receiving_status(
                    0,
                    Status::Stall,
                    endpoint,
                ));
            }
            tracing::debug!(?endpoint, notify, "Stopped interrupt receiving");
        }
    }

    /// Stops every stream of `interface`.
    pub(super) fn stop_interface(&mut self, inflight: &DataInFlight, interface: u8) {
        self.streams.retain(|&endpoint, stream| {
            let keep = stream.interface != interface;
            if !keep {
                inflight.cancel_interrupt_in(endpoint);
                tracing::debug!(?endpoint, interface, "Stopped interrupt receiving");
            }
            keep
        });
    }

    /// Handles one finished poll of a stream.
    ///
    /// A request of an earlier stream is dropped whatever it reports. For the
    /// current stream:
    ///
    /// - success pushes the data and resubmits;
    /// - cancellation pushes nothing and resubmits: the client aborted the
    ///   pipe underneath a running stream, as it does for a clear halt;
    /// - a stall ends the stream (see [`Self::fail`]). usbredirhost instead
    ///   clears the halt itself and restarts the stream; this leaves the clear
    ///   to the guest, and ending the stream bounds what a guest that never
    ///   clears it costs;
    /// - any other failure pushes a packet carrying the error and no data, and
    ///   resubmits, as usbredirhost does. A packet is the only prompt way to
    ///   report it: QEMU wakes the endpoint for a packet, but not for an
    ///   `interrupt_receiving_status`.
    pub(super) async fn complete(
        &mut self,
        usb: &UsbDeviceHandle,
        inflight: &mut DataInFlight,
        ctx: InterruptInContext,
        result: anyhow::Result<UsbRequestCompletion>,
        out: &mut Vec<Packet>,
    ) -> anyhow::Result<()> {
        let InterruptInContext { endpoint, epoch } = ctx;
        let Some(stream) = self
            .streams
            .get_mut(&endpoint)
            .filter(|stream| stream.epoch == epoch)
        else {
            return Ok(());
        };
        let length = stream.length;

        let data = match result {
            Ok(UsbRequestCompletion::Transfer(completion)) => {
                completion.status.map(|()| completion.data)
            }
            Ok(_) => anyhow::bail!("usb interrupt transfer produced an unexpected completion"),
            Err(error) => {
                tracing::warn!(?endpoint, error = %format_args!("{error:#}"), "USB interrupt transfer ended without a completion");
                Err(UsbError::Error)
            }
        };

        match data {
            Ok(data) if data.len() <= usize::from(length) => {
                stream.push(endpoint, Status::Success, Bytes::from(data), out);
            }
            Ok(data) => {
                tracing::warn!(
                    ?endpoint,
                    actual_length = data.len(),
                    "USB interrupt transfer returned more data than was requested"
                );
                stream.push(endpoint, Status::Babble, Bytes::new(), out);
            }
            Err(UsbError::Cancelled) => {}
            Err(UsbError::Stall) => {
                tracing::warn!(?endpoint, "USB interrupt endpoint stalled");
                self.fail(inflight, 0, endpoint, out);
                return Ok(());
            }
            Err(error) => {
                tracing::warn!(?endpoint, %error, "USB interrupt transfer failed");
                stream.push(endpoint, usbredir_status(error), Bytes::new(), out);
            }
        }

        if let Err(error) = submit(usb, inflight, ctx, length, 1).await {
            tracing::warn!(?endpoint, error = %format_args!("{error:#}"), "Failed to resubmit USB interrupt transfer");
            self.fail(inflight, 0, endpoint, out);
        }
        Ok(())
    }

    /// Ends a stream QEMU did not stop, reporting it as stalled.
    ///
    /// usbredir requires `Stall` for every such stop, and it is also the only
    /// status after which QEMU restarts the stream. `id` is the start request
    /// being answered, or zero for an unsolicited status.
    ///
    /// QEMU does not wake the endpoint for that status, so an xHCI guest
    /// waiting on the endpoint would never poll again to see it. A stall
    /// packet goes first to wake it, and it must precede the status: QEMU
    /// drops packets for a stream the status has already marked stopped. The
    /// guest then sees the stall twice, once from each, before QEMU restarts
    /// the stream.
    fn fail(
        &mut self,
        inflight: &DataInFlight,
        id: u64,
        endpoint: Endpoint,
        out: &mut Vec<Packet>,
    ) {
        if let Some(stream) = self.streams.get_mut(&endpoint) {
            stream.push(endpoint, Status::Stall, Bytes::new(), out);
        }
        self.halt(inflight, endpoint);
        out.push(Packet::interrupt_receiving_status(
            id,
            Status::Stall,
            endpoint,
        ));
    }

    fn halt(&mut self, inflight: &DataInFlight, endpoint: Endpoint) {
        if self.streams.remove(&endpoint).is_some() {
            inflight.cancel_interrupt_in(endpoint);
            tracing::debug!(?endpoint, "Stopped interrupt receiving");
        }
    }
}

/// Submits `count` requests for the stream `ctx` describes.
///
/// Each request is only awaited until it is queued, never until it completes:
/// an interrupt IN request completes only once the device has data, which for
/// an idle HID device can take minutes.
async fn submit(
    usb: &UsbDeviceHandle,
    inflight: &mut DataInFlight,
    ctx: InterruptInContext,
    length: u16,
    count: usize,
) -> anyhow::Result<()> {
    let address = EndpointAddress::from_raw(ctx.endpoint.raw())
        .map_err(|error| anyhow::anyhow!("invalid usb endpoint address: {error}"))?;

    for _ in 0..count {
        let pending = usb
            .interrupt_transfer(InterruptTransferRequest {
                endpoint: address,
                length: u32::from(length),
                data: Vec::new(),
            })
            .await
            .context("submit usb interrupt transfer")?;
        inflight.push(pending, Purpose::InterruptIn(ctx))?;
    }

    Ok(())
}
