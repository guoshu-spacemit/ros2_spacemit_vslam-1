// Read H.264 frames from RTSP and pass them to the active WebRTC viewer.
package main

import (
	"context"
	"errors"
	"fmt"
	"log"
	"time"

	"github.com/bluenviron/gortsplib/v5"
	"github.com/bluenviron/gortsplib/v5/pkg/base"
	"github.com/bluenviron/gortsplib/v5/pkg/format"
	"github.com/bluenviron/gortsplib/v5/pkg/format/rtph264"
	"github.com/pion/rtp"
)

type videoFrame struct {
	annexB   []byte
	duration time.Duration
	key      bool
	sequence uint64
}

func (g *gateway) pullVideo(ctx context.Context, source string) {
	u, err := base.ParseURL(source)
	if err != nil {
		log.Printf("invalid RTSP source: %v", err)
		return
	}
	for ctx.Err() == nil {
		err := g.playRTSP(ctx, u)
		g.setCodec("")
		if ctx.Err() != nil {
			return
		}
		log.Printf("RTSP input: %v", err)
		select {
		case <-ctx.Done():
			return
		case <-time.After(time.Second):
		}
	}
}

func (g *gateway) playRTSP(ctx context.Context, u *base.URL) error {
	protocol := gortsplib.ProtocolTCP
	client := &gortsplib.Client{
		Scheme: u.Scheme, Host: u.Host, Protocol: &protocol,
		ReadTimeout: 5 * time.Second, WriteTimeout: 3 * time.Second,
	}
	if err := client.Start(); err != nil {
		return err
	}
	defer client.Close()
	stop := context.AfterFunc(ctx, client.Close)
	defer stop()
	desc, _, err := client.Describe(u)
	if err != nil {
		return err
	}
	var h264 *format.H264
	medium := desc.FindFormat(&h264)
	if medium == nil {
		return fmt.Errorf("preview has no H.264 track")
	}
	decoder, err := h264.CreateDecoder()
	if err != nil {
		return err
	}
	if _, err := client.Setup(desc.BaseURL, medium, 0, 0); err != nil {
		return err
	}

	sps, pps := h264.SafeParams()
	var previous uint32
	var sequence uint64
	var codec string
	client.OnPacketRTP(medium, h264, func(packet *rtp.Packet) {
		units, err := decoder.Decode(packet)
		if err != nil {
			if !errors.Is(err, rtph264.ErrMorePacketsNeeded) &&
				!errors.Is(err, rtph264.ErrNonStartingPacketAndNoPrevious) {
				sequence++
			}
			return
		}
		unitsWithPicture := false
		key := false
		for _, unit := range units {
			if len(unit) == 0 {
				continue
			}
			switch unit[0] & 31 {
			case 1:
				unitsWithPicture = true
			case 5:
				unitsWithPicture = true
				key = true
			case 7:
				sps = append([]byte(nil), unit...)
			case 8:
				pps = append([]byte(nil), unit...)
			}
		}
		if !unitsWithPicture || len(sps) < 4 || len(pps) == 0 {
			return
		}
		if key {
			fmtp := fmt.Sprintf("level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=%x", sps[1:4])
			if fmtp != codec {
				codec = fmtp
				g.setCodec(codec)
				log.Printf("H.264 input ready, profile-level-id=%x", sps[1:4])
			}
		}
		if codec == "" {
			return
		}
		duration := time.Second / 30
		delta := packet.Timestamp - previous
		if sequence != 0 && delta > 0 && delta <= 90000 {
			duration = time.Duration(delta) * time.Second / 90000
		}
		previous = packet.Timestamp
		sequence++

		size := 0
		if key {
			size = len(sps) + len(pps) + 8
		}
		for _, unit := range units {
			size += len(unit) + 4
		}
		data := make([]byte, 0, size)
		appendUnit := func(unit []byte) {
			data = append(data, 0, 0, 0, 1)
			data = append(data, unit...)
		}
		if key {
			appendUnit(sps)
			appendUnit(pps)
		}
		for _, unit := range units {
			if len(unit) != 0 && unit[0]&31 != 7 && unit[0]&31 != 8 {
				appendUnit(unit)
			}
		}
		g.publish(videoFrame{annexB: data, duration: duration, key: key, sequence: sequence})
	})
	if _, err := client.Play(nil); err != nil {
		return err
	}
	return client.Wait()
}
