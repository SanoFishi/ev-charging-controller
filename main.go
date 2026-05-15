package main

import (
	"encoding/csv"
	"encoding/hex"
	"encoding/json"
	"flag"
	"fmt"
	"log"
	"net/http"
	"os"
	"strconv"
	"strings"
	"sync"
	"time"
)

type Phase string

const (
	PhaseDischarge Phase = "Discharge"
	PhaseFast      Phase = "FAST"
	PhaseSlow      Phase = "SLOW"
	PhasePaused    Phase = "Paused"
)

// Hysteresis around low SOC so we don't oscillate near 20%
const (
	LowOnThreshold  = 19.5 // below this -> auto ON (if armed, not locked, not paused, not latched)
	LowOffThreshold = 21.0 // above this -> re-arm auto ON
)


// 29-bit ID: PROTNO(0x160)<<20 | POWERTYPE(0)<<16 | DST<<8 | SRC(0xA0)
func buildID(dst byte) uint32 {
	prot := uint32(0x160)
	powertype := uint32(0)
	src := uint32(0xA0)
	return (prot << 20) | (powertype << 16) | (uint32(dst) << 8) | src
}

// 0x30 START/STOP (simulation: print frame)
func sendCANOnOff(dst byte, on bool) {
	id := buildID(dst)
	var payload [8]byte
	payload[0] = 0x00
	payload[1] = 0x30
	if on {
		// 00 00 00 00 -> START
		payload[2], payload[3], payload[4], payload[5] = 0x00, 0x00, 0x00, 0x00
	} else {
		// 00 01 00 00 -> STOP
		payload[2], payload[3], payload[4], payload[5] = 0x00, 0x01, 0x00, 0x00
	}
	cmd := "START"
	if !on {
		cmd = "STOP"
}
	fmt.Printf("SIMULATED CAN SEND -> ID=0x%X DATA=%s (dst=0x%02X, cmd=0x30 %s)\n",
		id, hex.EncodeToString(payload[:]), dst, cmd)
}

// 0x23 SET V/I (simulation: print frame; voltage in mV, current in mA, 24-bit big-endian)
func sendCANSetVI(dst byte, voltageMilliV int, currentMilliA int) {
	id := buildID(dst)
	var payload [8]byte
	payload[0] = 0x00
	payload[1] = 0x23
	v := uint32(voltageMilliV) & 0xFFFFFF
	c := uint32(currentMilliA) & 0xFFFFFF
	   payload[2] = byte((v >> 16) & 0xFF)
	payload[3] = byte((v >> 8) & 0xFF)
	payload[4] = byte(v & 0xFF)
	payload[5] = byte((c >> 16) & 0xFF)
	payload[6] = byte((c >> 8) & 0xFF)
	payload[7] = byte(c & 0xFF)

	fmt.Printf("SIMULATED CAN SEND -> ID=0x%X DATA=%s (dst=0x%02X, cmd=0x23 SET VI: %d mV, %d mA)\n",
		id, hex.EncodeToString(payload[:]), dst, voltageMilliV, currentMilliA)
}

// ------- Simulation core -------

type Sim struct {
	mu sync.Mutex

	DstAddr      byte
	DischargeSec int
	FastSec      int
	SlowSec      int

	Battery  float64 // %
	Charging bool
	Phase    Phase

	// Control flags
	ManualLock    bool // if true: no auto-ON until user presses /on
	AutoOnArmed   bool // if true: auto-ON may fire once when <= LowOnThreshold
	SafetyLatched bool // if true: safety fault has latched; must press /on to clear
	Paused        bool // if true: fully stopped (no discharge/charge)

	AlarmMask uint32 // safety demo: active alarm bits

	LogWriter  *csv.Writer
	LogFile    *os.File
	Ticker     *time.Ticker
	StopTicker chan struct{}
}

func clamp(x, lo, hi float64) float64 {
	if x < lo {
		return lo
	}
	if x > hi {
		return hi
	}
	return x
}

func (s *Sim) rates() (dischargeRate, fastRate, slowRate float64) {
	// percent per second for each phase
	dischargeRate = (100.0 - 20.0) / float64(s.DischargeSec)
	fastRate = (80.0 - 20.0) / float64(s.FastSec)
	slowRate = (100.0 - 80.0) / float64(s.SlowSec)
	return
}

func (s *Sim) etaSeconds() int {
	dRate, fRate, slRate := s.rates()
	switch s.Phase {
	case PhaseDischarge:
		if s.Battery <= 20 {
			return 0
		}
		remain := s.Battery - 20.0
		sec := int(remain / dRate)
		if sec < 0 {
			sec = 0
		}
		return sec
	case PhaseFast:
		if s.Battery >= 80 {
			return 0
		}
		remain := 80.0 - s.Battery
		sec := int(remain / fRate)
		if sec < 0 {
			sec = 0
		}
		return sec
	case PhaseSlow:
		if s.Battery >= 100 {
			return 0
		}
		remain := 100.0 - s.Battery
		sec := int(remain / slRate)
		if sec < 0 {
			sec = 0
		}
		return sec
	case PhasePaused:
		return 0
	default:
		return 0
	}
}

// ASCII progress bar for console
func (s *Sim) progressBar(width int) string {
	filled := int((s.Battery / 100.0) * float64(width))
	if filled < 0 {
		filled = 0
	}
	if filled > width {
		filled = width
	}
	return "[" + strings.Repeat("#", filled) + strings.Repeat("-", width-filled) + "]"
}

// Example "bad" alarm bits (demo)
var badBits = map[int]string{
	11: "CAN loss",
	13: "Output OFF fault",
	17: "Overvoltage",
	19: "Short circuit",
}

func (s *Sim) anyBadAlarm() (bool, string) {
	for bit, name := range badBits {
		if (s.AlarmMask>>uint(bit))&1 == 1 {
			return true, fmt.Sprintf("Alarm bit %d: %s", bit, name)
		}
	}
	return false, ""
}

func (s *Sim) tick() {
	s.mu.Lock()
	defer s.mu.Unlock()

	// If paused: freeze everything (no discharge/charge), keep PhasePaused
	if s.Paused {
		s.Phase = PhasePaused
		s.printLine()
		s.writeRow("Paused")
		return
	}

	// SAFETY: if a bad alarm appears, latch and pause
	if bad, why := s.anyBadAlarm(); bad && !s.SafetyLatched {
		s.SafetyLatched = true
		s.Charging = false
		s.Paused = true
		s.Phase = PhasePaused
		s.log("OFF by SAFETY (latched)", why)
		sendCANOnOff(s.DstAddr, false)
		fmt.Printf("⚠️  SAFETY LATCHED: %s (mask=0x%X)\n", why, s.AlarmMask)
		// After latching, we stop here (paused logic will run next tick)
		s.printLine()
		s.writeRow("SafetyLatched")
		return
	}

	// Rearm auto-ON if not charging and SOC above upper threshold (and no blocks)
	if !s.Charging && !s.SafetyLatched && !s.ManualLock && s.Battery > LowOffThreshold {
		s.AutoOnArmed = true
	}

	dRate, fRate, slRate := s.rates()

	// Auto ON with hysteresis (only if allowed and not latched)
	if !s.Charging && !s.ManualLock && !s.SafetyLatched && s.AutoOnArmed && s.Battery <= LowOnThreshold {
		s.Charging = true
		s.Phase = PhaseFast
		s.log("ON", "auto at low SOC with hysteresis")
		sendCANOnOff(s.DstAddr, true)
		sendCANSetVI(s.DstAddr, 700000, 20000)
		s.AutoOnArmed = false
	}

	// Charge / Discharge logic (only if not latched and not paused)
	if !s.SafetyLatched {
		if s.Charging {
			if s.Battery < 80.0 {
				s.Phase = PhaseFast
				s.Battery += fRate
			} else if s.Battery >= 80.0 && s.Battery < 100.0 {
				s.Phase = PhaseSlow
				sendCANSetVI(s.DstAddr, 700000, 5000) // smaller current for topping
				s.Battery += slRate
			} else {
				// Full
				s.Battery = 100.0
				s.Charging = false
				// after reaching 100% we do NOT pause: we go to Discharge in normal mode
				s.Phase = PhaseDischarge
				s.log("OFF", "reached 100%")
				sendCANOnOff(s.DstAddr, false)
				fmt.Printf("✅ OFF | level=%5.1f%% | fully charged\n\n", s.Battery)
			}
		} else {
			// Normal discharge only when not paused
			s.Phase = PhaseDischarge
			s.Battery -= dRate
		}
	}

	s.Battery = clamp(s.Battery, 0, 100)

	s.printLine()
	s.writeRow("")
}

func (s *Sim) printLine() {
	status := "Charging"
	if !s.Charging {
		status = "Discharge"
		if s.Paused {
			status = "Paused"
		}
	}
	eta := s.etaSeconds()
	bar := s.progressBar(30)
	fmt.Printf("time=%s | lvl=%5.1f%% %s | phase=%-9s | status=%-8s | ETA=%3ds | alarms=0x%X | lock=%v | paused=%v | latched=%v\n",
		time.Now().Format("15:04:05"), s.Battery, bar, s.Phase, status, eta, s.AlarmMask, s.ManualLock, s.Paused, s.SafetyLatched)
}

func (s *Sim) writeRow(note string) {
	status := "Charging"
	if !s.Charging {
		status = "Discharge"
		if s.Paused {
			status = "Paused"
		}
	}
	_ = s.LogWriter.Write([]string{
		time.Now().Format(time.RFC3339),
		fmt.Sprintf("%.1f", s.Battery),
		string(s.Phase),
		status,
		fmt.Sprintf("%d", s.etaSeconds()),
		fmt.Sprintf("0x%X", s.AlarmMask),
		note,
	})
	s.LogWriter.Flush()
}

func (s *Sim) log(event, note string) {
	_ = s.LogWriter.Write([]string{
		time.Now().Format(time.RFC3339),
		fmt.Sprintf("%.1f", s.Battery),
		string(s.Phase),
		event,
		fmt.Sprintf("%d", s.etaSeconds()),
		fmt.Sprintf("0x%X", s.AlarmMask),
		note,
	})
	s.LogWriter.Flush()
}

func (s *Sim) startLoop() {
	s.Ticker = time.NewTicker(1 * time.Second)
	s.StopTicker = make(chan struct{})
	go func() {
		for {
			select {
			case <-s.Ticker.C:
				s.tick()
			case <-s.StopTicker:
				return
			}
		}
	}()
}

// ------------------- HTTP -------------------

func (s *Sim) httpStatus(w http.ResponseWriter, r *http.Request) {
	s.mu.Lock()
	defer s.mu.Unlock()
	resp := map[string]any{
		"level":         s.Battery,
		"charging":      s.Charging,
		"phase":         string(s.Phase),
		"eta_seconds":   s.etaSeconds(),
		"alarm_mask":    fmt.Sprintf("0x%X", s.AlarmMask),
		"dst_addr":      fmt.Sprintf("0x%02X", s.DstAddr),
		"manual_lock":   s.ManualLock,
		"paused":        s.Paused,
		"safety_latched": s.SafetyLatched,
		"now":           time.Now().Format(time.RFC3339),
	}
	w.Header().Set("Content-Type", "application/json")
	_ = json.NewEncoder(w).Encode(resp)
}

// ON: unpause; if safety-latched, clear and start charging now
func (s *Sim) httpOn(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		http.Error(w, "use POST", http.StatusMethodNotAllowed)
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()

	s.ManualLock = false
	s.Paused = false

	if s.SafetyLatched {
		// Clear safety latch and alarm mask, then start charging
		s.SafetyLatched = false
		s.AlarmMask = 0
	}

	if !s.Charging {
		// Force start charging on ON (your requested behavior)
		s.Charging = true
		s.Phase = PhaseFast
		s.log("ON (manual)", "")
		sendCANOnOff(s.DstAddr, true)
		sendCANSetVI(s.DstAddr, 700000, 20000)
	}
	w.WriteHeader(http.StatusNoContent)
}

// OFF: pause everything (no discharge, no charge)
func (s *Sim) httpOff(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		http.Error(w, "use POST", http.StatusMethodNotAllowed)
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()

	s.ManualLock = true
	s.Paused = true
	s.Charging = false
	s.Phase = PhasePaused
	s.log("OFF (manual)", "paused")
	sendCANOnOff(s.DstAddr, false)

	w.WriteHeader(http.StatusNoContent)
}

// /alarm?mask=0x20000 (e.g., bit 17 overvoltage)
// This simulates a fault; tick() will latch it and pause.
func (s *Sim) httpAlarm(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		http.Error(w, "use POST", http.StatusMethodNotAllowed)
		return
	}
	maskStr := r.URL.Query().Get("mask")
	if maskStr == "" {
		http.Error(w, "use ?mask=0xABCD", http.StatusBadRequest)
		return
	}

	var val uint64
	var err error
	if strings.HasPrefix(maskStr, "0x") || strings.HasPrefix(maskStr, "0X") {
		val, err = strconv.ParseUint(maskStr[2:], 16, 32)
	} else {
		val, err = strconv.ParseUint(maskStr, 16, 32)
	}
	if err != nil {
		http.Error(w, "bad mask", http.StatusBadRequest)
		return
	}

	s.mu.Lock()
	s.AlarmMask = uint32(val)
	s.log("ALARM MASK SET", fmt.Sprintf("mask=0x%X", s.AlarmMask))
	s.mu.Unlock()

	w.WriteHeader(http.StatusNoContent)
}

func main() {
	// Shorter defaults as requested: 30s discharge, 20s fast, 20s slow
	dstAddr := flag.Int("dstAddr", 1, "charger destination address (1..63)")
	dischargeSec := flag.Int("dischargeSec", 30, "seconds to go 100% -> 20% (discharge)")
	fastSec := flag.Int("fastSec", 20, "seconds to go 20% -> 80% (FAST charge)")
	slowSec := flag.Int("slowSec", 20, "seconds to go 80% -> 100% (SLOW charge)")
	flag.Parse()

	logFile, err := os.OpenFile("logs.csv", os.O_CREATE|os.O_WRONLY|os.O_APPEND, 0644)
	if err != nil {
		log.Fatal(err)
	}
	defer logFile.Close()
	writer := csv.NewWriter(logFile)
	defer writer.Flush()
	if fi, _ := logFile.Stat(); fi.Size() == 0 {
		_ = writer.Write([]string{"time", "level", "phase", "status", "eta", "alarm_mask", "note"})
		writer.Flush()
	}

	sim := &Sim{
		DstAddr:       byte(*dstAddr),
		DischargeSec:  *dischargeSec,
		FastSec:       *fastSec,
		SlowSec:       *slowSec,
		Battery:       100.0,
		Charging:      false,
		Phase:         PhaseDischarge,
		AlarmMask:     0,
		LogWriter:     writer,
		LogFile:       logFile,
		ManualLock:    false, // allow auto-ON by default
		AutoOnArmed:   true,  // armed on start
		SafetyLatched: false,
		Paused:        false, // start active (not paused)
	}
	sim.startLoop()

	// API
	http.HandleFunc("/status", sim.httpStatus)
	http.HandleFunc("/on", sim.httpOn)
	http.HandleFunc("/off", sim.httpOff)
	http.HandleFunc("/alarm", sim.httpAlarm)

	// Static UI (serve ./static/index.html)
	http.Handle("/", http.FileServer(http.Dir("./static")))

	fmt.Println(" EVCC DEMO (Go): hysteresis @20%, full pause ON/OFF, safety latch + UI")
	fmt.Println("HTTP on http://localhost:8080  |  GET /status  |  POST /on  |  POST /off  |  POST /alarm?mask=0x20000 (OV)")
	log.Fatal(http.ListenAndServe(":8080", nil))
}
