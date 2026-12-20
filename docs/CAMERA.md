# Camera streaming via the navui CT (go2rtc)

The robot camera is **not** streamed directly from the robot to viewers
(headset/UI). Instead the `navui` CT (`10.10.0.50`, CT 120 on shockwave) runs
go2rtc, pulls the single camera RTSP source, and fans it out locally to navui
and the VR headset. This keeps robot TX to one on-demand RTSP stream.

```
camera (OpenIPC/Majestic, H.264 1080p30)
  └─ RTSP via radxa 10.10.0.75:554/stream=0
       └─ go2rtc on navui CT 10.10.0.50 (on-demand pull)
            ├─ MSE  (HTTP/WS via nginx /cam/) → navui UI / browser / headset
            └─ WebRTC (signaling via /cam/api/webrtc, media on :8555) → headset
```

## Production setup (navui CT 120, `10.10.0.50`)

- Binary: `/usr/local/bin/go2rtc` (v1.11.0), systemd unit `go2rtc.service`
  (`User=go2rtc`, `ExecStart=/usr/local/bin/go2rtc -config /etc/go2rtc/go2rtc.yaml`).
- Config: `/etc/go2rtc/go2rtc.yaml` (contains the camera RTSP credentials;
  do not commit it):

```yaml
api:
  listen: "127.0.0.1:1984"
  origin: "*"
rtsp:
  listen: "127.0.0.1:8554"
webrtc:
  listen: ":8555"                 # TCP+UDP on all interfaces (LAN WebRTC)
  candidates:
    - "10.10.0.50:8555"           # explicit host candidate for LAN clients
streams:
  camera: "rtsp://<user>:<pass>@radxa-cubie-a7s.home.arpa:554/stream=0"
```

- nginx (`/etc/nginx/sites-available/navui`, same `/cam/` block as
  `navui/docker/nginx.conf.template`) proxies `/cam/` to
  `http://127.0.0.1:1984/` with WebSocket upgrade headers for MSE/signaling.
- Ports: nginx `:80` on the CT, go2rtc API/RTSP loopback only, and WebRTC
  TCP/UDP `:8555` reachable on the LAN. nftables on CT 120 uses default accept;
  if a firewall is added later, allow `8555/tcp` and `8555/udp` from LAN.
- No auth is configured on `/cam/`, go2rtc, or `:8555`; only the robot agent
  API is protected by Basic/Bearer auth. Keep this on the trusted LAN; to lock
  it down add nginx `auth_basic` on `/cam/` and/or local firewall rules.

## How a client receives the stream

Camera source name is `camera`.

| Mode | URL / API | Notes |
|---|---|---|
| MSE player | `http://10.10.0.50/cam/stream.html?src=camera&mode=mse` | Used by navui; low latency over LAN |
| MSE WebSocket | `ws://10.10.0.50/cam/api/ws?src=camera` | Same-origin via nginx `/cam/` |
| WebRTC player | `http://10.10.0.50/cam/webrtc.html?src=camera` | Signaling through `/cam/`, media on CT `:8555` |
| WebRTC signaling | `POST http://10.10.0.50/cam/api/webrtc?src=camera` | JSON body `{"type":"offer","sdp":"..."}`; answer SDP advertises `10.10.0.50:8555` host candidates |
| MP4 (testing) | `http://10.10.0.50/cam/api/stream.mp4?src=camera` | Handy for `curl`/`ffplay` and on-demand checks |

For a headset/WebXR app: WebRTC gives the lowest latency (signaling via the
nginx `/cam/` path, ICE/media directly to `10.10.0.50:8555`). MSE is the
fallback when WebRTC is not needed. If the page is served over HTTPS, use
`wss`/HTTPS for signaling to avoid mixed-content blocking (headset-side
concern).

## On-demand behavior (no clients = no video flux)

go2rtc starts the RTSP producer lazily when the first consumer attaches and
stops it when the last consumer leaves. Verified on CT 120:

- Idle (`GET http://127.0.0.1:1984/api/streams` on the CT): `consumers` is
  empty/`null` and there is **no** established TCP connection from
  `10.10.0.50` to `10.10.0.75:554`.
- During playback: one RTSP connection `10.10.0.50 -> 10.10.0.75:554` and one
  active producer; multiple viewers share that producer (CT fans out locally).
- After the last consumer closes: the RTSP connection drops and `/api/streams`
  returns the configured source URL with no active producer/consumer.

Note: a signaling-only WebRTC offer that never completes ICE can hold a
consumer/producer until ICE timeout; real browser/headset clients release on
disconnect. To drop all active consumers immediately, restart `go2rtc`.

## Replicating on another CT / SBC

1. Install go2rtc binary and a systemd unit running as a dedicated user with
   `/etc/go2rtc/go2rtc.yaml`.
2. Set `streams.camera` to the camera RTSP URL, set `api`/`rtsp` listen to
   loopback, and set `webrtc.listen: ":8555"` plus a `candidates` entry with
   the CT's LAN address (`<ct-ip>:8555`).
3. Put nginx in front with `/cam/` proxying to `127.0.0.1:1984/` including
   `Upgrade`/`Connection` headers.
4. Ensure TCP/UDP 8555 and nginx :80 are reachable from the LAN.
5. Point navui's `/cam/` iframe (`/cam/stream.html?src=camera&mode=mse`) and
   any headset client at the CT address; do not point viewers at the robot.
