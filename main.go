//go:build windows

// simconnect-bridge sends full flight data from Microsoft Flight Simulator to
// the G1000 app over UDP.
//
// It is a single executable with no runtime, no installer and no dependencies:
// copy g1000-bridge.exe next to nothing at all, double-click it, and every
// device on the network running the app comes alive.
//
// Why SimConnect rather than FSUIPC
// ---------------------------------
// SimConnect ships with the simulator, so users need nothing else. It also asks
// for values by name and unit — "INDICATED ALTITUDE", "feet" — instead of raw
// memory offsets with hand-rolled scale factors, which removes an entire class
// of silent conversion bug.
//
// Why this exists at all
// ----------------------
// Every off-the-shelf bridge (FS2FF, EFBConnect, MSFS2020 GPS Out) implements
// ForeFlight's UDP spec, which carries position, attitude and traffic and has
// no sentence for air data. So none of them can send indicated airspeed or
// indicated altitude, and a PFD driven by them has to draw an air-data failure.
// This adds the XADC sentence, which carries exactly that.
//
// Usage
//
//	g1000-bridge.exe                 broadcast to the whole network (default)
//	g1000-bridge.exe -to 192.168.1.42   send to one device instead
//	g1000-bridge.exe -dump           print every value once and exit
//	g1000-bridge.exe -watch          print values continuously, send nothing
//
// Verify before trusting it
// -------------------------
// The simvar names and units below are canonical, but two sign conventions have
// caught out everyone who has ever written one of these: MSFS reports pitch
// positive when the nose is DOWN, and bank positive when rolling LEFT. Both are
// negated here. Run -watch, put the aircraft in a known attitude, and confirm
// that nose-up reads positive and a right bank reads positive before you fly
// with it.
package main

import (
	"flag"
	"fmt"
	"net"
	"os"
	"strings"
	"syscall"
	"time"
	"unsafe"
)

// ---------------------------------------------------------------------------
// The data set. Order here is the order SimConnect fills the struct, so this
// table is the single source of truth for both the request and the decode.
// ---------------------------------------------------------------------------

type simvar struct {
	name  string  // SimConnect variable name
	unit  string  // SimConnect unit name
	scale float64 // applied after read; -1 flips a sign convention
	note  string
}

var simvars = []simvar{
	{"PLANE LATITUDE", "degrees", 1, ""},
	{"PLANE LONGITUDE", "degrees", 1, ""},
	{"PLANE ALTITUDE", "feet", 1, "true altitude, for XGPS"},
	{"INDICATED ALTITUDE", "feet", 1, "baro-corrected — what the altitude tape needs"},
	{"AIRSPEED INDICATED", "knots", 1, ""},
	{"GROUND VELOCITY", "knots", 1, ""},
	{"VERTICAL SPEED", "feet per minute", 1, ""},
	{"PLANE PITCH DEGREES", "degrees", -1, "SIGN: MSFS reports +ve nose DOWN — verify"},
	{"PLANE BANK DEGREES", "degrees", -1, "SIGN: MSFS reports +ve bank LEFT — verify"},
	{"PLANE HEADING DEGREES TRUE", "degrees", 1, ""},
	{"GPS GROUND TRUE TRACK", "degrees", 1, ""},
	{"KOHLSMAN SETTING HG", "inHg", 1, ""},
	{"AMBIENT TEMPERATURE", "celsius", 1, ""},
	{"TURN COORDINATOR BALL", "position", 1 / 127.0, "slip/skid, -127..127 → g-ish"},
	{"AIRSPEED TRUE", "knots", 1, "the Guide puts TAS below the airspeed indicator"},
	// Engine indication — the EIS pane.
	{"GENERAL ENG RPM:1", "rpm", 1, ""},
	{"ENG FUEL FLOW GPH:1", "gallons per hour", 1, ""},
	{"GENERAL ENG OIL PRESSURE:1", "psi", 1, ""},
	{"GENERAL ENG OIL TEMPERATURE:1", "fahrenheit", 1, ""},
	{"GENERAL ENG EXHAUST GAS TEMPERATURE:1", "fahrenheit", 1, ""},
	{"SUCTION PRESSURE", "inHg", 1, "vacuum"},
	{"FUEL LEFT QUANTITY", "gallons", 1, ""},
	{"FUEL RIGHT QUANTITY", "gallons", 1, ""},
	{"ELECTRICAL MAIN BUS VOLTAGE", "volts", 1, ""},
	{"ELECTRICAL BATTERY LOAD", "amperes", 1, ""},
	{"GENERAL ENG ELAPSED TIME:1", "hours", 1, ""},
}

// Indices into the decoded values, named so the sentence builder reads clearly.
const (
	iLat = iota
	iLon
	iTrueAltFt
	iIndicatedAltFt
	iIASKt
	iGroundKt
	iVSFpm
	iPitchDeg
	iBankDeg
	iHeadingTrue
	iTrack
	iKollsmanInHg
	iOATC
	iBall
	iTASKt
	iRPM
	iFuelFlow
	iOilPress
	iOilTemp
	iEGT
	iVacuum
	iFuelLeft
	iFuelRight
	iVolts
	iAmps
	iEngHours
)

// ---------------------------------------------------------------------------
// SimConnect bindings. The DLL ships with the simulator.
// ---------------------------------------------------------------------------

const (
	objectIDUser      = 0
	dataTypeFloat64   = 4
	periodSimFrame    = 3
	recvIDException   = 1
	recvIDOpen        = 2
	recvIDQuit        = 3
	recvIDSimObject   = 8
	defineID          = 1
	requestID         = 1
	simObjectDataHead = 40 // bytes of SIMCONNECT_RECV_SIMOBJECT_DATA before the payload
)

type simConnect struct {
	handle uintptr
	dll    *syscall.LazyDLL

	open                *syscall.LazyProc
	closeProc           *syscall.LazyProc
	addToDataDefinition *syscall.LazyProc
	requestDataOnObject *syscall.LazyProc
	getNextDispatch     *syscall.LazyProc
}

func dial(appName string) (*simConnect, error) {
	dll := syscall.NewLazyDLL("SimConnect.dll")
	if err := dll.Load(); err != nil {
		return nil, fmt.Errorf(
			"could not load SimConnect.dll: %w\n"+
				"It ships with the simulator. Put this exe in a folder where Windows can\n"+
				"find the DLL, or copy SimConnect.dll next to it", err)
	}

	sc := &simConnect{
		dll:                 dll,
		open:                dll.NewProc("SimConnect_Open"),
		closeProc:           dll.NewProc("SimConnect_Close"),
		addToDataDefinition: dll.NewProc("SimConnect_AddToDataDefinition"),
		requestDataOnObject: dll.NewProc("SimConnect_RequestDataOnSimObject"),
		getNextDispatch:     dll.NewProc("SimConnect_GetNextDispatch"),
	}

	name, err := syscall.BytePtrFromString(appName)
	if err != nil {
		return nil, err
	}
	r, _, _ := sc.open.Call(
		uintptr(unsafe.Pointer(&sc.handle)),
		uintptr(unsafe.Pointer(name)),
		0, 0, 0, 0,
	)
	if int32(r) < 0 {
		return nil, fmt.Errorf(
			"SimConnect_Open failed (0x%X)\n"+
				"Is the simulator running and loaded into a flight?", uint32(r))
	}
	return sc, nil
}

func (sc *simConnect) define() error {
	for _, v := range simvars {
		name, err := syscall.BytePtrFromString(v.name)
		if err != nil {
			return err
		}
		unit, err := syscall.BytePtrFromString(v.unit)
		if err != nil {
			return err
		}
		r, _, _ := sc.addToDataDefinition.Call(
			sc.handle,
			uintptr(defineID),
			uintptr(unsafe.Pointer(name)),
			uintptr(unsafe.Pointer(unit)),
			uintptr(dataTypeFloat64),
			0,          // fEpsilon
			0xFFFFFFFF, // DatumID: unused
		)
		if int32(r) < 0 {
			return fmt.Errorf("AddToDataDefinition(%q, %q) failed (0x%X) — "+
				"check the name and unit spelling", v.name, v.unit, uint32(r))
		}
	}
	return nil
}

func (sc *simConnect) request() error {
	r, _, _ := sc.requestDataOnObject.Call(
		sc.handle,
		uintptr(requestID),
		uintptr(defineID),
		uintptr(objectIDUser),
		uintptr(periodSimFrame),
		0, 0, 0, 0,
	)
	if int32(r) < 0 {
		return fmt.Errorf("RequestDataOnSimObject failed (0x%X)", uint32(r))
	}
	return nil
}

// poll returns the next set of values, or nil if nothing is waiting.
func (sc *simConnect) poll() ([]float64, error) {
	var ptr uintptr
	var size uint32
	r, _, _ := sc.getNextDispatch.Call(
		sc.handle,
		uintptr(unsafe.Pointer(&ptr)),
		uintptr(unsafe.Pointer(&size)),
	)
	if int32(r) < 0 || ptr == 0 {
		return nil, nil // nothing pending; not an error
	}

	// The buffer belongs to SimConnect, not the Go heap, so it will not move.
	// Even so, walk it with unsafe.Add rather than uintptr arithmetic: keeping a
	// pointer as an integer between statements is what the rules actually forbid.
	base := unsafe.Pointer(ptr) //nolint:govet // C-owned buffer, see above

	// SIMCONNECT_RECV: dwSize, dwVersion, dwID.
	id := *(*uint32)(unsafe.Add(base, 8))
	switch id {
	case recvIDSimObject:
		values := make([]float64, len(simvars))
		for i := range simvars {
			raw := *(*float64)(unsafe.Add(base, simObjectDataHead+i*8))
			values[i] = raw * simvars[i].scale
		}
		return values, nil
	case recvIDException:
		code := *(*uint32)(unsafe.Add(base, 12))
		return nil, fmt.Errorf("SimConnect exception %d — usually a bad simvar name or unit", code)
	case recvIDQuit:
		return nil, fmt.Errorf("the simulator closed the connection")
	case recvIDOpen:
		return nil, nil
	}
	return nil, nil
}

func (sc *simConnect) close() {
	if sc.handle != 0 {
		sc.closeProc.Call(sc.handle)
		sc.handle = 0
	}
}

// ---------------------------------------------------------------------------
// Sim Link sentences
// ---------------------------------------------------------------------------

func sentences(v []float64, suffix string) string {
	var b strings.Builder
	// XGPS: longitude first, altitude in metres, groundspeed in m/s.
	fmt.Fprintf(&b, "XGPS%s,%.5f,%.5f,%.1f,%.1f,%.2f\n",
		suffix, v[iLon], v[iLat], v[iTrueAltFt]*0.3048,
		norm360(v[iTrack]), v[iGroundKt]/1.943844)
	fmt.Fprintf(&b, "XATT%s,%.1f,%.2f,%.2f\n",
		suffix, norm360(v[iHeadingTrue]), v[iPitchDeg], v[iBankDeg])
	// The air data no off-the-shelf bridge can carry.
	fmt.Fprintf(&b, "XADC%s,%.1f,%.0f,%.0f,%.2f,%.1f,%.3f,%.1f\n",
		suffix, v[iIASKt], v[iIndicatedAltFt], v[iVSFpm],
		v[iKollsmanInHg], v[iOATC], v[iBall], v[iTASKt])
	// Engine indication. Sent alongside the flight data at the same rate; the
	// pane is read at a glance rather than scanned, but a stale engine gauge is
	// no better than a stale airspeed tape.
	fmt.Fprintf(&b, "XEIS%s,%.0f,%.1f,%.1f,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.0f,%.1f\n",
		suffix, v[iRPM], v[iFuelFlow], v[iOilPress], v[iOilTemp], v[iEGT],
		v[iVacuum], v[iFuelLeft], v[iFuelRight], v[iVolts], v[iAmps], v[iEngHours])
	return b.String()
}

func norm360(d float64) float64 {
	d = float64(int(d)%360) + (d - float64(int(d)))
	if d < 0 {
		d += 360
	}
	return d
}

// ---------------------------------------------------------------------------

func main() {
	to := flag.String("to", "", "send to one address instead of broadcasting")
	port := flag.Int("port", 49002, "UDP port")
	rate := flag.Float64("rate", 30, "maximum packets per second (0 = uncapped)")
	suffix := flag.String("suffix", "MSFS", "source suffix on each sentence tag")
	dump := flag.Bool("dump", false, "print every value once and exit")
	watch := flag.Bool("watch", false, "print values continuously, send nothing")
	flag.Parse()

	fmt.Println("G1000 Sim Link bridge — MSFS via SimConnect")

	sc, err := dial("G1000 Bridge")
	if err != nil {
		fmt.Fprintln(os.Stderr, "\n"+err.Error())
		pause()
		os.Exit(1)
	}
	defer sc.close()

	if err := sc.define(); err != nil {
		fmt.Fprintln(os.Stderr, "\n"+err.Error())
		pause()
		os.Exit(1)
	}
	if err := sc.request(); err != nil {
		fmt.Fprintln(os.Stderr, "\n"+err.Error())
		pause()
		os.Exit(1)
	}

	dest := "255.255.255.255"
	if *to != "" {
		dest = *to
	}
	addr := &net.UDPAddr{IP: net.ParseIP(dest), Port: *port}
	conn, err := net.DialUDP("udp", nil, addr)
	if err != nil {
		fmt.Fprintln(os.Stderr, "could not open UDP socket:", err)
		pause()
		os.Exit(1)
	}
	defer conn.Close()

	if *dump || *watch {
		fmt.Println("Reading. Ctrl-C to stop.")
	} else if *to == "" {
		fmt.Printf("Broadcasting on UDP %d, up to %.0f Hz.\n", *port, *rate)
		fmt.Println("Every device on this network running the app will pick it up.")
	} else {
		fmt.Printf("Sending to %s:%d, up to %.0f Hz.\n", dest, *port, *rate)
	}
	fmt.Println("Ctrl-C to stop.")
	fmt.Println()

	// Send when the simulator delivers, not on a fixed tick.
	//
	// SimConnect is asked for SIM_FRAME data, so it produces samples at the
	// simulator's frame rate — 30 to 60 a second and often more. The first
	// version of this loop ticked at a fixed 10 Hz and threw the rest away,
	// which put a hard 100 ms staircase on everything downstream no matter how
	// good the receiver was. Now every sample goes out as it arrives, with only
	// a cap to stop a very high frame rate flooding the network.
	minInterval := time.Duration(0)
	if *rate > 0 {
		minInterval = time.Duration(float64(time.Second) / *rate)
	}

	var lastSend time.Time
	sent, received := 0, 0
	lastReport := time.Now()
	var latest []float64

	for {
		values, err := sc.poll()
		if err != nil {
			fmt.Fprintln(os.Stderr, err)
			pause()
			return
		}
		if values == nil {
			// Nothing pending. Sleep briefly rather than spinning a core.
			time.Sleep(500 * time.Microsecond)
			continue
		}
		latest = values
		received++

		if *dump || *watch {
			printValues(latest)
			if *dump {
				return
			}
			time.Sleep(time.Second)
			continue
		}

		now := time.Now()
		if now.Sub(lastSend) < minInterval {
			continue
		}
		conn.Write([]byte(sentences(latest, *suffix)))
		lastSend = now
		sent++

		if now.Sub(lastReport) >= 2*time.Second {
			elapsed := now.Sub(lastReport).Seconds()
			fmt.Printf("  %5.0f/s from sim   %5.0f/s sent   IAS %5.1f   ALT %6.0f   VS %+5.0f   pitch %+5.1f   bank %+5.1f\n",
				float64(received)/elapsed, float64(sent)/elapsed,
				latest[iIASKt], latest[iIndicatedAltFt], latest[iVSFpm],
				latest[iPitchDeg], latest[iBankDeg])
			received, sent = 0, 0
			lastReport = now
		}
	}
}

func printValues(v []float64) {
	fmt.Printf("%-28s %14s  %-16s %s\n", "simvar", "value", "unit", "note")
	fmt.Println(strings.Repeat("-", 96))
	for i, s := range simvars {
		fmt.Printf("%-28s %14.4f  %-16s %s\n", s.name, v[i], s.unit, s.note)
	}
	fmt.Println()
}

// pause keeps the console window open when the exe is double-clicked and fails.
func pause() {
	fmt.Println("\nPress Enter to close.")
	fmt.Scanln()
}
