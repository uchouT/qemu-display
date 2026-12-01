#[cfg(windows)]
use crate::win32::Fd;
#[cfg(unix)]
use std::os::unix::net::UnixStream;
use std::{
    convert::TryFrom,
    sync::{Arc, RwLock},
};
#[cfg(windows)]
use uds_windows::UnixStream;
#[cfg(unix)]
use zbus::Fd;
use zbus::{Connection, ObjectPath};

use crate::{
    util, ConsoleListener, ConsoleListenerHandler, ConsoleListenerMap, ConsoleListenerMapHandler,
    KeyboardProxy, MouseProxy, MultiTouchProxy, Result,
};
#[cfg(windows)]
use crate::{ConsoleListenerD3d11, ConsoleListenerD3d11Handler};
#[cfg(unix)]
use crate::{ConsoleListenerScanoutDmabuf2, ConsoleListenerScanoutDmabuf2Handler};

#[zbus::proxy(default_service = "org.qemu", interface = "org.qemu.Display1.Console")]
pub trait Console {
    /// RegisterListener method
    fn register_listener(&self, listener: Fd<'_>) -> zbus::Result<()>;

    /// SetUIInfo method
    #[zbus(name = "SetUIInfo")]
    fn set_ui_info(
        &self,
        width_mm: u16,
        height_mm: u16,
        xoff: i32,
        yoff: i32,
        width: u32,
        height: u32,
    ) -> zbus::Result<()>;

    #[zbus(property)]
    fn label(&self) -> zbus::Result<String>;

    #[zbus(property)]
    fn head(&self) -> zbus::Result<u32>;

    #[zbus(property)]
    fn type_(&self) -> zbus::Result<String>;

    #[zbus(property)]
    fn width(&self) -> zbus::Result<u32>;

    #[zbus(property)]
    fn height(&self) -> zbus::Result<u32>;
}

#[derive(derive_more::Debug, Clone)]
pub struct Console {
    #[debug(skip)]
    pub proxy: ConsoleProxy<'static>,
    #[debug(skip)]
    pub keyboard: KeyboardProxy<'static>,
    #[debug(skip)]
    pub mouse: MouseProxy<'static>,
    #[debug(skip)]
    pub multi_touch: MultiTouchProxy<'static>,
    listener: Arc<RwLock<Option<Connection>>>,
    #[cfg(windows)]
    peer_pid: u32,
}

impl Console {
    pub async fn new(conn: &Connection, idx: u32, #[cfg(windows)] peer_pid: u32) -> Result<Self> {
        let obj_path = ObjectPath::try_from(format!("/org/qemu/Display1/Console_{idx}"))?;
        let proxy = ConsoleProxy::builder(conn).path(&obj_path).build().await?;
        let keyboard = KeyboardProxy::builder(conn).path(&obj_path).build().await?;
        let mouse = MouseProxy::builder(conn).path(&obj_path).build().await?;
        let multi_touch = MultiTouchProxy::builder(conn)
            .path(&obj_path)
            .build()
            .await?;
        Ok(Self {
            proxy,
            keyboard,
            mouse,
            multi_touch,
            listener: Arc::new(RwLock::new(None)),
            #[cfg(windows)]
            peer_pid,
        })
    }

    pub async fn label(&self) -> Result<String> {
        Ok(self.proxy.label().await?)
    }

    pub async fn width(&self) -> Result<u32> {
        Ok(self.proxy.width().await?)
    }

    pub async fn height(&self) -> Result<u32> {
        Ok(self.proxy.height().await?)
    }

    /// Prepare a listener connection and serve the base listener interface.
    ///
    /// Nothing is shared with QEMU until [`ConsoleListenerSetup::register`] is
    /// called, so extra interfaces may be served in between without racing
    /// against QEMU's first calls.
    ///
    /// The connection itself is only built by
    /// [`ConsoleListenerSetup::register`]: with the socket not yet handed to
    /// QEMU, authentication would wait for a reply that never comes.
    #[tracing::instrument(skip(self, handler))]
    pub async fn listener<H: ConsoleListenerHandler>(
        &self,
        handler: H,
    ) -> Result<ConsoleListenerSetup> {
        let (fd, stream) = UnixStream::pair()?;
        let builder = zbus::connection::Builder::unix_stream(stream)
            .p2p()
            .serve_at(LISTENER_PATH, ConsoleListener::new(handler));
        #[cfg(windows)]
        let builder = builder.auth_mechanism(zbus::conn::AuthMechanism::Anonymous);
        Ok(ConsoleListenerSetup {
            console: self.clone(),
            builder,
            fd,
        })
    }

    /// Registers the base listener interface and hands the listener socket to
    /// QEMU.
    ///
    /// Prefer [`Console::listener`] when extra interfaces must be served too:
    /// QEMU calls `ScanoutMap` as soon as it learns about the listener, and
    /// stops sharing memory with it if that call fails. An interface added
    /// afterwards with [`Console::set_map_listener`] may miss that call, after
    /// which every frame is copied.
    #[tracing::instrument(skip(self, handler))]
    pub async fn register_listener<H: ConsoleListenerHandler>(&self, handler: H) -> Result<()> {
        self.listener(handler).await?.register().await
    }

    /// Serves the `ScanoutMap` interface on an already registered listener.
    ///
    /// QEMU may have called `ScanoutMap` before this point, and it does not
    /// retry a failed call: shared memory stays disabled for the session.
    /// [`Console::listener`] avoids the race by serving the interface before
    /// [`ConsoleListenerSetup::register`].
    ///
    /// Returns whether the interface was added, i.e. was not served before.
    #[tracing::instrument(skip(self, handler))]
    pub async fn set_map_listener<H: ConsoleListenerMapHandler>(&self, handler: H) -> Result<bool> {
        let listener = self.listener.write().unwrap().take();
        match listener {
            Some(l) => {
                let res = l
                    .object_server()
                    .at(
                        "/org/qemu/Display1/Listener",
                        ConsoleListenerMap::new(handler),
                    )
                    .await
                    .map(|replaced| replaced.is_none())
                    .map_err(|e| e.into());
                *self.listener.write().unwrap() = Some(l);
                res
            }
            _ => Err(crate::Error::Failed("Must call register first!".into())),
        }
    }

    /// Serves the D3D11 scanout interface on an already registered listener.
    ///
    /// Same ordering caveat as [`Console::set_map_listener`]; prefer
    /// [`ConsoleListenerSetup::serve_d3d11`].
    ///
    /// Returns whether the interface was added, i.e. was not served before.
    #[cfg(windows)]
    pub async fn set_d3d11_listener<H: ConsoleListenerD3d11Handler>(
        &self,
        handler: H,
    ) -> Result<bool> {
        let conn = self.listener.read().unwrap().clone();
        if let Some(l) = conn {
            return l
                .object_server()
                .at(
                    "/org/qemu/Display1/Listener",
                    ConsoleListenerD3d11::new(handler),
                )
                .await
                .map(|replaced| replaced.is_none())
                .map_err(|e| e.into());
        }

        Err(crate::Error::Failed("Must call register first!".into()))
    }

    /// Serves the dmabuf scanout interface on an already registered listener.
    ///
    /// Same ordering caveat as [`Console::set_map_listener`]; prefer
    /// [`ConsoleListenerSetup::serve_scanout_dmabuf2`].
    ///
    /// Returns whether the interface was added, i.e. was not served before.
    #[cfg(unix)]
    pub async fn set_scanout_dmabuf2_listener<H: ConsoleListenerScanoutDmabuf2Handler>(
        &self,
        handler: H,
    ) -> Result<bool> {
        let conn = self.listener.read().unwrap().clone();
        if let Some(l) = conn {
            return l
                .object_server()
                .at(
                    "/org/qemu/Display1/Listener",
                    ConsoleListenerScanoutDmabuf2::new(handler),
                )
                .await
                .map(|replaced| replaced.is_none())
                .map_err(|e| e.into());
        }

        Err(crate::Error::Failed("Must call register first!".into()))
    }

    /// Drops the listener connection and ends the current session.
    pub fn unregister_listener(&self) {
        *self.listener.write().unwrap() = None;
    }
}

const LISTENER_PATH: &str = "/org/qemu/Display1/Listener";

/// A listener connection that is not yet shared with QEMU.
///
/// Serve the interfaces QEMU may call, then hand the connection over with
/// [`ConsoleListenerSetup::register`]. The interfaces are part of the
/// connection builder, so they are installed before zbus starts reading from
/// the socket.
#[must_use = "the listener is not shared with QEMU until registered"]
pub struct ConsoleListenerSetup {
    console: Console,
    builder: zbus::connection::Builder<'static>,
    fd: UnixStream,
}

impl ConsoleListenerSetup {
    /// Serve the `ScanoutMap` interface, for shared-memory scanouts.
    pub async fn serve_map<H: ConsoleListenerMapHandler>(self, handler: H) -> Result<Self> {
        let ConsoleListenerSetup {
            console,
            builder,
            fd,
        } = self;
        Ok(ConsoleListenerSetup {
            console,
            builder: builder.serve_at(LISTENER_PATH, ConsoleListenerMap::new(handler)),
            fd,
        })
    }

    /// Serve the D3D11 scanout interface.
    #[cfg(windows)]
    pub async fn serve_d3d11<H: ConsoleListenerD3d11Handler>(self, handler: H) -> Result<Self> {
        let ConsoleListenerSetup {
            console,
            builder,
            fd,
        } = self;
        Ok(ConsoleListenerSetup {
            console,
            builder: builder.serve_at(LISTENER_PATH, ConsoleListenerD3d11::new(handler)),
            fd,
        })
    }

    /// Serve the dmabuf scanout interface.
    #[cfg(unix)]
    pub async fn serve_scanout_dmabuf2<H: ConsoleListenerScanoutDmabuf2Handler>(
        self,
        handler: H,
    ) -> Result<Self> {
        let ConsoleListenerSetup {
            console,
            builder,
            fd,
        } = self;
        Ok(ConsoleListenerSetup {
            console,
            builder: builder.serve_at(LISTENER_PATH, ConsoleListenerScanoutDmabuf2::new(handler)),
            fd,
        })
    }

    /// Hand the listener socket to QEMU and build the connection.
    ///
    /// The socket must be passed first: QEMU only replies to authentication
    /// once it knows the listener.
    #[tracing::instrument(skip(self))]
    pub async fn register(self) -> Result<()> {
        let fd = util::prepare_uds_pass(
            #[cfg(windows)]
            self.console.peer_pid,
            &self.fd,
        )?;
        self.console.proxy.register_listener(fd).await?;
        let conn = self.builder.build().await?;
        *self.console.listener.write().unwrap() = Some(conn);
        Ok(())
    }
}
