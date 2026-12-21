// Package main serves a single WebRTC viewer and forwards panel touch events.
package main

import (
	"context"
	"crypto/rand"
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"io"
	"log"
	"math"
	"net"
	"net/http"
	"os"
	"os/signal"
	"strings"
	"sync"
	"sync/atomic"
	"syscall"
	"time"

	"github.com/pion/interceptor"
	"github.com/pion/webrtc/v4"
	"github.com/pion/webrtc/v4/pkg/media"
	"golang.org/x/sys/unix"
)

type session struct {
	id        [16]byte
	cancel    context.CancelFunc
	connected atomic.Bool
	frames    chan videoFrame
}

type gateway struct {
	ctx     context.Context
	touchFD int
	touch   *unix.SockaddrUnix
	iceIP   net.IP
	mu      sync.Mutex
	codec   string
	viewer  *session
}

func (g *gateway) setCodec(codec string) {
	g.mu.Lock()
	defer g.mu.Unlock()
	if codec != g.codec && g.viewer != nil {
		g.viewer.cancel()
	}
	g.codec = codec
}

func (g *gateway) publish(frame videoFrame) {
	g.mu.Lock()
	viewer := g.viewer
	g.mu.Unlock()
	if viewer != nil && viewer.connected.Load() {
		select {
		case viewer.frames <- frame:
		default:
			// A sequence gap makes the writer wait for the next IDR.
		}
	}
}

func (g *gateway) offer(w http.ResponseWriter, r *http.Request) {
	if !strings.HasPrefix(r.Header.Get("Content-Type"), "application/sdp") {
		http.Error(w, "expected application/sdp", http.StatusUnsupportedMediaType)
		return
	}
	offer, err := io.ReadAll(http.MaxBytesReader(w, r.Body, 64<<10))
	if err != nil {
		http.Error(w, "invalid SDP body", http.StatusBadRequest)
		return
	}
	if stat, err := os.Stat(g.touch.Name); err != nil || stat.Mode()&os.ModeSocket == 0 {
		http.Error(w, "trajectory touch input is unavailable", http.StatusServiceUnavailable)
		return
	}
	ctx, cancel := context.WithCancel(g.ctx)
	viewer := &session{cancel: cancel, frames: make(chan videoFrame, 4)}
	if _, err := rand.Read(viewer.id[:]); err != nil {
		cancel()
		http.Error(w, "session creation failed", http.StatusInternalServerError)
		return
	}
	g.mu.Lock()
	codec := g.codec
	if codec == "" || g.viewer != nil {
		busy := g.viewer != nil
		g.mu.Unlock()
		cancel()
		if busy {
			http.Error(w, "a viewer is already connected", http.StatusConflict)
		} else {
			http.Error(w, "waiting for an H.264 keyframe", http.StatusServiceUnavailable)
		}
		return
	}
	g.viewer = viewer
	g.mu.Unlock()

	created := false
	defer func() {
		if !created {
			cancel()
		}
	}()
	peer, err := g.newPeer(codec)
	if err != nil {
		g.remove(viewer)
		log.Printf("create peer: %v", err)
		http.Error(w, "peer creation failed", http.StatusInternalServerError)
		return
	}
	go func() {
		<-ctx.Done()
		g.sendTouch(viewer.id, 4, 0, 0)
		_ = peer.Close()
		g.remove(viewer)
	}()
	peer.OnConnectionStateChange(func(state webrtc.PeerConnectionState) {
		viewer.connected.Store(state == webrtc.PeerConnectionStateConnected)
		if state == webrtc.PeerConnectionStateFailed || state == webrtc.PeerConnectionStateClosed {
			cancel()
		}
	})
	peer.OnDataChannel(func(channel *webrtc.DataChannel) {
		if channel.Label() == "touch" {
			g.attachTouch(viewer, channel)
		} else {
			_ = channel.Close()
		}
	})
	if err := peer.SetRemoteDescription(webrtc.SessionDescription{
		Type: webrtc.SDPTypeOffer, SDP: string(offer),
	}); err != nil {
		http.Error(w, "could not accept SDP", http.StatusBadRequest)
		return
	}
	track, err := webrtc.NewTrackLocalStaticSample(h264Codec(codec), "preview", "go2")
	if err != nil {
		http.Error(w, "could not create H.264 track", http.StatusInternalServerError)
		return
	}
	sender, err := peer.AddTrack(track)
	if err != nil {
		http.Error(w, "could not add H.264 track", http.StatusBadRequest)
		return
	}
	go func() {
		buffer := make([]byte, 1500)
		for {
			if _, _, err := sender.Read(buffer); err != nil {
				return
			}
		}
	}()
	answer, err := peer.CreateAnswer(nil)
	if err != nil {
		http.Error(w, "could not negotiate video", http.StatusBadRequest)
		return
	}
	gathered := webrtc.GatheringCompletePromise(peer)
	if err := peer.SetLocalDescription(answer); err != nil {
		http.Error(w, "could not set SDP answer", http.StatusBadRequest)
		return
	}
	select {
	case <-gathered:
	case <-r.Context().Done():
		return
	case <-ctx.Done():
		http.Error(w, "video source changed", http.StatusServiceUnavailable)
		return
	case <-time.After(5 * time.Second):
		http.Error(w, "ICE gathering timed out", http.StatusGatewayTimeout)
		return
	}

	go viewer.writeVideo(ctx, track)
	time.AfterFunc(15*time.Second, func() {
		if !viewer.connected.Load() {
			cancel()
		}
	})
	w.Header().Set("Content-Type", "application/sdp")
	w.Header().Set("Location", "/whep/"+hex.EncodeToString(viewer.id[:]))
	w.WriteHeader(http.StatusCreated)
	if _, err = io.WriteString(w, peer.LocalDescription().SDP); err == nil {
		created = true
	}
}

func h264Codec(fmtp string) webrtc.RTPCodecCapability {
	return webrtc.RTPCodecCapability{
		MimeType: webrtc.MimeTypeH264, ClockRate: 90000, SDPFmtpLine: fmtp,
		RTCPFeedback: []webrtc.RTCPFeedback{{Type: "nack"}},
	}
}

func (g *gateway) newPeer(codec string) (*webrtc.PeerConnection, error) {
	engine := &webrtc.MediaEngine{}
	if err := engine.RegisterCodec(webrtc.RTPCodecParameters{
		RTPCodecCapability: h264Codec(codec), PayloadType: 102,
	}, webrtc.RTPCodecTypeVideo); err != nil {
		return nil, err
	}
	// The Android offer includes audio. Negotiate an inactive audio section
	// so bundled clients retain ICE attributes even without an audio track.
	if err := engine.RegisterCodec(webrtc.RTPCodecParameters{
		RTPCodecCapability: webrtc.RTPCodecCapability{
			MimeType: webrtc.MimeTypeOpus, ClockRate: 48000, Channels: 2,
		},
		PayloadType: 111,
	}, webrtc.RTPCodecTypeAudio); err != nil {
		return nil, err
	}
	registry := &interceptor.Registry{}
	if err := webrtc.RegisterDefaultInterceptors(engine, registry); err != nil {
		return nil, err
	}
	settings := webrtc.SettingEngine{}
	settings.SetSCTPMaxMessageSize(1024)
	if g.iceIP != nil {
		settings.SetIncludeLoopbackCandidate(g.iceIP.IsLoopback())
		settings.SetIPFilter(func(ip net.IP) bool { return ip.Equal(g.iceIP) })
	}
	api := webrtc.NewAPI(webrtc.WithMediaEngine(engine), webrtc.WithInterceptorRegistry(registry),
		webrtc.WithSettingEngine(settings))
	return api.NewPeerConnection(webrtc.Configuration{})
}

func (g *gateway) remove(viewer *session) {
	g.mu.Lock()
	if g.viewer == viewer {
		g.viewer = nil
	}
	g.mu.Unlock()
}

func (g *gateway) disconnect(w http.ResponseWriter, r *http.Request) {
	g.mu.Lock()
	viewer := g.viewer
	g.mu.Unlock()
	if viewer == nil || r.PathValue("id") != hex.EncodeToString(viewer.id[:]) {
		http.NotFound(w, r)
		return
	}
	viewer.cancel()
	w.WriteHeader(http.StatusNoContent)
}

func (viewer *session) writeVideo(ctx context.Context, track *webrtc.TrackLocalStaticSample) {
	var previous uint64
	started := false
	for {
		select {
		case <-ctx.Done():
			return
		case frame := <-viewer.frames:
			if !viewer.connected.Load() || (started && frame.sequence != previous+1) {
				started = false
			}
			if !started && (!frame.key || !viewer.connected.Load()) {
				continue
			}
			if err := track.WriteSample(media.Sample{Data: frame.annexB, Duration: frame.duration}); err != nil {
				log.Printf("video write: %v", err)
				started = false
				continue
			}
			started = true
			previous = frame.sequence
		}
	}
}

type touchMessage struct {
	Type   string   `json:"type"`
	Action string   `json:"action"`
	X      *float64 `json:"x"`
	Y      *float64 `json:"y"`
}

func (g *gateway) attachTouch(viewer *session, channel *webrtc.DataChannel) {
	lastMove := time.Time{}
	channel.OnClose(func() { g.sendTouch(viewer.id, 4, 0, 0) })
	channel.OnMessage(func(message webrtc.DataChannelMessage) {
		if !message.IsString || len(message.Data) > 256 {
			return
		}
		var event touchMessage
		if json.Unmarshal(message.Data, &event) != nil || event.Type != "touch" ||
			event.X == nil || event.Y == nil || *event.X < 0 || *event.X > 1 || *event.Y < 0 || *event.Y > 1 {
			return
		}
		switch event.Action {
		case "down":
			g.sendTouch(viewer.id, 1, *event.X, *event.Y)
		case "move":
			now := time.Now()
			if now.Sub(lastMove) >= time.Second/60 {
				g.sendTouch(viewer.id, 2, *event.X, *event.Y)
				lastMove = now
			}
		case "up":
			g.sendTouch(viewer.id, 3, *event.X, *event.Y)
		case "cancel":
			g.sendTouch(viewer.id, 4, 0, 0)
		}
	})
}

func (g *gateway) sendTouch(id [16]byte, phase byte, x, y float64) {
	var packet [13]byte
	copy(packet[:8], id[:8])
	binary.BigEndian.PutUint16(packet[8:10], uint16(math.Round(x*65535)))
	binary.BigEndian.PutUint16(packet[10:12], uint16(math.Round(y*65535)))
	packet[12] = phase
	_ = unix.Sendto(g.touchFD, packet[:], unix.MSG_DONTWAIT, g.touch)
}

func main() {
	if err := run(); err != nil {
		log.Fatal(err)
	}
}

func run() error {
	listen := flag.String("listen", "127.0.0.1:8890", "HTTP signaling address")
	iceAddress := flag.String("ice-ip", "", "Limit ICE to this local IP address")
	source := flag.String("rtsp", "rtsp://127.0.0.1:8554/left", "MPP H.264 preview")
	socket := flag.String("touch-socket", "", "Unix datagram socket used by the trajectory panel")
	flag.Parse()
	if *socket == "" {
		return fmt.Errorf("pass -touch-socket with the panel's configured path")
	}
	iceIP := net.ParseIP(*iceAddress)
	if *iceAddress != "" && (iceIP == nil || iceIP.IsUnspecified()) {
		return fmt.Errorf("-ice-ip requires a specific local IP address")
	}
	fd, err := unix.Socket(unix.AF_UNIX, unix.SOCK_DGRAM|unix.SOCK_NONBLOCK|unix.SOCK_CLOEXEC, 0)
	if err != nil {
		return err
	}
	defer unix.Close(fd)
	ctx, cancel := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer cancel()
	g := &gateway{ctx: ctx, touchFD: fd, touch: &unix.SockaddrUnix{Name: *socket}, iceIP: iceIP}
	routes := http.NewServeMux()
	routes.HandleFunc("OPTIONS /whep", func(w http.ResponseWriter, _ *http.Request) {
		w.WriteHeader(http.StatusNoContent)
	})
	routes.HandleFunc("POST /whep", g.offer)
	routes.HandleFunc("DELETE /whep/{id}", g.disconnect)
	server := &http.Server{
		Addr: *listen, Handler: routes, ReadHeaderTimeout: 3 * time.Second,
		ReadTimeout: 6 * time.Second, WriteTimeout: 10 * time.Second, IdleTimeout: 30 * time.Second,
	}
	go g.pullVideo(ctx, *source)
	go func() {
		<-ctx.Done()
		shutdown, stop := context.WithTimeout(context.Background(), 3*time.Second)
		defer stop()
		_ = server.Shutdown(shutdown)
	}()
	log.Printf("WebRTC signaling on %s/whep", *listen)
	err = server.ListenAndServe()
	if errors.Is(err, http.ErrServerClosed) {
		return nil
	}
	return err
}
