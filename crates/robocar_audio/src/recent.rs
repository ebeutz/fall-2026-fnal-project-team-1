//! What came of each client's last form, kept for the page it is redirected to: the main
//! page's results (`web::Results`) and the Settings page's (`Settings::remember`).

use std::collections::HashMap;
use std::net::IpAddr;
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// How long a client's last result is kept.
pub(crate) const KEPT: Duration = Duration::from_secs(10 * 60);
/// Clients whose last result is kept at once; past that the oldest is forgotten.
pub(crate) const CLIENTS: usize = 64;

/// The last result of each client, by its address, for [`KEPT`].
#[derive(Debug)]
pub(crate) struct Recent<T>(Mutex<HashMap<IpAddr, (Instant, T)>>);

impl<T> Default for Recent<T> {
    fn default() -> Self {
        Recent(Mutex::new(HashMap::new()))
    }
}

impl<T: Clone> Recent<T> {
    /// Keep `value` as `client`'s last result, at `now`.
    pub(crate) fn put(&self, client: IpAddr, now: Instant, value: T) {
        let mut all = self.0.lock().unwrap_or_else(|p| p.into_inner());
        all.retain(|_, (t, _)| now.saturating_duration_since(*t) < KEPT);
        if !all.contains_key(&client) && all.len() >= CLIENTS {
            if let Some(oldest) = all.iter().min_by_key(|(_, (t, _))| *t).map(|(c, _)| *c) {
                all.remove(&oldest);
            }
        }
        all.insert(client, (now, value));
    }

    /// `client`'s last result, if it is recent at `now`.
    pub(crate) fn get(&self, client: IpAddr, now: Instant) -> Option<T> {
        let all = self.0.lock().unwrap_or_else(|p| p.into_inner());
        let (t, value) = all.get(&client)?;
        (now.saturating_duration_since(*t) < KEPT).then(|| value.clone())
    }

    /// The clients whose result is kept.
    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.0.lock().unwrap_or_else(|p| p.into_inner()).len()
    }
}
