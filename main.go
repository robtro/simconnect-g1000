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
	"bytes"
	"compress/gzip"
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"math"
	"net"
	"net/http"
	"os"
	"path/filepath"
	"sort"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"syscall"
	"time"
	"unsafe"
)

// ---------------------------------------------------------------------------
// Device discovery
//
// Why this exists: broadcast is the wrong delivery mode for a 30 Hz stream
// over Wi-Fi, and no amount of receiver tuning fixes it.
//
// 802.11 treats the two cases nothing alike. A unicast frame is acknowledged,
// retried if it is lost, rate-adapted to the fastest the link supports, and
// delivered the instant it arrives. A broadcast frame is *buffered by the
// access point* and released only on a DTIM beacon — typically every 100 to
// 300 ms, so power-saving clients can sleep between them — then sent at the
// lowest basic rate with no acknowledgement and no retry.
//
// So a perfectly smooth stream leaves this program and reaches the device as
// lumps a fifth of a second apart with holes punched in them. That is exactly
// the reported symptom: -to (unicast) is smooth, the default (broadcast) is
// not, and the difference is in the air rather than in either program.
//
// The fix has to make the steady state unicast without making the user find
// and type an IP address. So the app announces itself on a second port, and
// this end unicasts to whoever answered. Broadcast stays as the bootstrap that
// gets the first packet through; once a device is known it stops, because a
// device receiving both copies is back to being fed duplicates.
const discoveryPort = 49003

// Where the app sends commands back. Telemetry flows out on 49002, discovery on
// 49003, and control comes in here — one direction per port, so a stray packet
// can never be mistaken for the other kind.
const commandPort = 49004

// listenForCommands turns `XCMD` sentences from the app into simulator events.
//
// Format: XCMD,<NAME>,<value>
//
// Values are decimal; each handler converts to whatever unit the simulator's key
// event expects, and those units are not guesses — they are the documented ones,
// noted at each case because several are surprising (Kohlsman wants
// millibars × 16, the radio events want BCD).
func listenForCommands(sc *simConnect) {
	conn, err := net.ListenUDP("udp", &net.UDPAddr{Port: commandPort})
	if err != nil {
		fmt.Fprintf(os.Stderr, "could not listen for commands on %d: %v\n", commandPort, err)
		return
	}
	defer conn.Close()
	fmt.Printf("Listening for commands on UDP %d.\n", commandPort)

	buf := make([]byte, 1024)
	for {
		n, _, err := conn.ReadFromUDP(buf)
		if err != nil {
			return
		}
		for _, line := range strings.Split(string(buf[:n]), "\n") {
			handleCommand(sc, strings.TrimSpace(line))
		}
	}
}

func handleCommand(sc *simConnect, line string) {
	if !strings.HasPrefix(line, "XCMD") {
		return
	}
	parts := strings.Split(line, ",")
	if len(parts) < 2 {
		return
	}
	name := strings.ToUpper(strings.TrimSpace(parts[1]))
	var value float64
	if len(parts) >= 3 {
		value, _ = strconv.ParseFloat(strings.TrimSpace(parts[2]), 64)
	}

	send := func(event string, v int32) {
		if err := sc.transmit(event, v); err != nil {
			fmt.Fprintln(os.Stderr, " ", err)
			return
		}
		fmt.Printf("  → %s %v\n", event, v)
	}

	switch name {
	case "HDG":
		// HEADING_BUG_SET takes whole degrees.
		send("HEADING_BUG_SET", int32(math.Round(value)))
	case "ALT":
		// AP_ALT_VAR_SET_ENGLISH takes feet.
		send("AP_ALT_VAR_SET_ENGLISH", int32(math.Round(value)))
	case "VS":
		// AP_VS_VAR_SET_ENGLISH takes feet per minute.
		send("AP_VS_VAR_SET_ENGLISH", int32(math.Round(value)))
	case "BARO":
		// KOHLSMAN_SET wants millibars × 16, NOT inches of mercury. Sending
		// inches sets the altimeter to something near sea-level nonsense.
		send("KOHLSMAN_SET", int32(math.Round(value*33.8639*16)))
	case "CRS":
		// VOR1_SET takes whole degrees; it is also the OBS course under FMS.
		send("VOR1_SET", int32(math.Round(value)))
	case "CRS2":
		send("VOR2_SET", int32(math.Round(value)))
	case "COM1":
		send("COM_STBY_RADIO_SET_HZ", int32(math.Round(value*1e6)))
	case "COM2":
		send("COM2_STBY_RADIO_SET_HZ", int32(math.Round(value*1e6)))
	case "NAV1":
		send("NAV1_STBY_SET_HZ", int32(math.Round(value*1e6)))
	case "NAV2":
		send("NAV2_STBY_SET_HZ", int32(math.Round(value*1e6)))
	case "COM1SWAP":
		send("COM_STBY_RADIO_SWAP", 0)
	case "COM2SWAP":
		send("COM2_RADIO_SWAP", 0)
	case "NAV1SWAP":
		send("NAV1_RADIO_SWAP", 0)
	case "NAV2SWAP":
		send("NAV2_RADIO_SWAP", 0)
	// Autopilot. These are toggles on the simulator side, so the app sends them
	// as presses of the corresponding bezel key rather than as a desired state —
	// mirroring a state we cannot read back would drift out of step.
	case "AP":
		send("AP_MASTER", 0)
	case "FD":
		send("TOGGLE_FLIGHT_DIRECTOR", 0)
	case "APHDG":
		send("AP_HDG_HOLD", 0)
	case "APNAV":
		send("AP_NAV1_HOLD", 0)
	case "APALT":
		send("AP_ALT_HOLD", 0)
	case "APVS":
		send("AP_VS_HOLD", 0)
	case "APFLC":
		send("FLIGHT_LEVEL_CHANGE", 0)
	case "APAPR":
		send("AP_APR_HOLD", 0)
	case "NOSEUP":
		send("AP_VS_VAR_INC", 0)
	case "NOSEDN":
		send("AP_VS_VAR_DEC", 0)
	default:
		fmt.Fprintf(os.Stderr, "  unknown command %q\n", name)
	}
}

// How long a device stays known after its last announcement. The app announces
// every 2 s, so this tolerates two lost announcements before dropping back to
// broadcast — and lost announcements are likely, since they are themselves
// broadcast.
const deviceTimeout = 7 * time.Second

type registry struct {
	mu      sync.Mutex
	devices map[string]time.Time
}

func newRegistry() *registry {
	return &registry{devices: map[string]time.Time{}}
}

func (r *registry) seen(ip string, at time.Time) (isNew bool) {
	r.mu.Lock()
	defer r.mu.Unlock()
	_, known := r.devices[ip]
	r.devices[ip] = at
	return !known
}

// live returns the devices still within the timeout, and drops the rest.
func (r *registry) live(now time.Time) []string {
	r.mu.Lock()
	defer r.mu.Unlock()
	var out []string
	for ip, at := range r.devices {
		if now.Sub(at) > deviceTimeout {
			delete(r.devices, ip)
			fmt.Printf("  device %s went quiet — back to broadcast if it was the last one\n", ip)
			continue
		}
		out = append(out, ip)
	}
	return out
}

// listenForDevices records every device that announces itself.
//
// The announcement is deliberately trivial: any datagram whose text starts
// with "G1000" counts. The useful content is the source address, which is the
// one thing the app cannot tell us and we cannot guess.
func listenForDevices(reg *registry) {
	conn, err := net.ListenUDP("udp", &net.UDPAddr{Port: discoveryPort})
	if err != nil {
		fmt.Fprintf(os.Stderr, "could not listen for devices on %d: %v\n", discoveryPort, err)
		fmt.Fprintln(os.Stderr, "falling back to broadcast — expect choppy motion")
		return
	}
	defer conn.Close()

	buf := make([]byte, 512)
	for {
		n, from, err := conn.ReadFromUDP(buf)
		if err != nil {
			return
		}
		if !strings.HasPrefix(string(buf[:n]), "G1000") {
			continue
		}
		if reg.seen(from.IP.String(), time.Now()) {
			fmt.Printf("  found device %s — sending straight to it\n", from.IP)
		}
	}
}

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
	// Constant-speed airframes only, but always read: the app decides whether the
	// gauge exists, and a bridge that omitted the value would make that decision
	// for it.
	{"ENG MANIFOLD PRESSURE:1", "inHg", 1, ""},
	{"ENG CYLINDER HEAD TEMPERATURE:1", "fahrenheit", 1, ""},
	{"ENG PERCENT MAX RPM:1", "percent", 1, ""},
	// Wind, for the PFD's wind window. AMBIENT WIND DIRECTION is degrees TRUE
	// and is the direction the wind blows FROM, which is the aviation
	// convention the display wants — no reciprocal needed.
	{"AMBIENT WIND DIRECTION", "degrees", 1, ""},
	{"AMBIENT WIND VELOCITY", "knots", 1, ""},
	// VOR bearing and DME, so the HSI's bearing pointers have something to point
	// at. NAV RADIAL is the radial FROM the station; bearing TO it is the
	// reciprocal, taken on the app side where the display convention lives.
	{"NAV HAS NAV:1", "bool", 1, ""},
	{"NAV RADIAL:1", "degrees", 1, ""},
	{"NAV DME:1", "nautical miles", 1, ""},
	{"NAV HAS NAV:2", "bool", 1, ""},
	{"NAV RADIAL:2", "degrees", 1, ""},
	{"NAV DME:2", "nautical miles", 1, ""},
	// What the SIMULATOR currently has set. These close the loop: the app adopts
	// any of these that differs from what it last sent, so a change made in the
	// cockpit — or by another add-on — shows up on the display.
	{"COM ACTIVE FREQUENCY:1", "MHz", 1, ""},
	{"COM STANDBY FREQUENCY:1", "MHz", 1, ""},
	{"COM ACTIVE FREQUENCY:2", "MHz", 1, ""},
	{"COM STANDBY FREQUENCY:2", "MHz", 1, ""},
	{"NAV ACTIVE FREQUENCY:1", "MHz", 1, ""},
	{"NAV STANDBY FREQUENCY:1", "MHz", 1, ""},
	{"NAV ACTIVE FREQUENCY:2", "MHz", 1, ""},
	{"NAV STANDBY FREQUENCY:2", "MHz", 1, ""},
	{"AUTOPILOT HEADING LOCK DIR", "degrees", 1, ""},
	{"AUTOPILOT ALTITUDE LOCK VAR", "feet", 1, ""},
	{"NAV OBS:1", "degrees", 1, ""},
	// Autopilot / flight director mode state, for the AFCS status box.
	//
	// Read rather than remembered: the mode keys the app sends are TOGGLES, so
	// the app cannot know which modes ended up active. Mirroring a state we
	// cannot read would drift out of step the first time anything else — the
	// aircraft's own panel, a failure, a mode reversion — changed it, and a
	// status box that lies about which mode is flying the aeroplane is worse
	// than no status box.
	{"AUTOPILOT MASTER", "bool", 1, ""},
	{"AUTOPILOT FLIGHT DIRECTOR ACTIVE", "bool", 1, ""},
	{"AUTOPILOT YAW DAMPER", "bool", 1, ""},
	{"AUTOPILOT HEADING LOCK", "bool", 1, ""},
	{"AUTOPILOT NAV1 LOCK", "bool", 1, ""},
	{"AUTOPILOT APPROACH HOLD", "bool", 1, ""},
	{"AUTOPILOT BACKCOURSE HOLD", "bool", 1, ""},
	{"AUTOPILOT GLIDESLOPE HOLD", "bool", 1, ""},
	{"AUTOPILOT PITCH HOLD", "bool", 1, ""},
	{"AUTOPILOT ALTITUDE LOCK", "bool", 1, ""},
	{"AUTOPILOT VERTICAL HOLD", "bool", 1, ""},
	{"AUTOPILOT FLIGHT LEVEL CHANGE", "bool", 1, ""},
	{"AUTOPILOT VERTICAL HOLD VAR", "feet per minute", 1, ""},
	{"AUTOPILOT AIRSPEED HOLD VAR", "knots", 1, ""},
	// What the autopilot is COUPLED to. The Guide annunciates the navigation
	// source — FMS, VOR, LOC — not a generic "NAV", because the whole point of
	// the annunciation is telling GPS roll steering apart from tracking a raw
	// ground station.
	{"GPS DRIVES NAV1", "bool", 1, ""},
	{"NAV HAS LOCALIZER:1", "bool", 1, ""},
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
	iManifold
	iCHT
	iPctPower
	iWindDirDeg
	iWindKt
	iNav1HasNav
	iNav1Radial
	iNav1DME
	iNav2HasNav
	iNav2Radial
	iNav2DME
	iCom1Act
	iCom1Sby
	iCom2Act
	iCom2Sby
	iNav1Act
	iNav1Sby
	iNav2Act
	iNav2Sby
	iHdgBug
	iAltSel
	iObs1
	iApMaster
	iFdActive
	iYawDamper
	iApHdg
	iApNav
	iApApr
	iApBc
	iApGs
	iApPit
	iApAlt
	iApVs
	iApFlc
	iApVsVar
	iApIasVar
	iGpsDrivesNav
	iNav1HasLoc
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

	// AI traffic. A second definition and request, because traffic cannot come
	// through the same channel as own-aircraft data: that one asks for ONE object
	// (the user's), whereas traffic needs RequestDataOnSimObjectType, which
	// answers once per object found and reports how many there were.
	recvIDSimObjectByType = 9
	trafficDefineID       = 2
	// A RING of request IDs rather than one.
	//
	// Re-issuing a request ID while the previous request with that ID is still
	// outstanding raises DUPLICATE_ID, and how long a sweep takes depends on how
	// many aircraft are in range — so any fixed interval is a bet. Rotating
	// through eight IDs makes the collision structurally impossible instead of
	// merely unlikely, which is the right trade for a fault I cannot reproduce.
	trafficRequestBase = 200
	trafficRequestRing = 8
	// SIMCONNECT_SIMOBJECT_TYPE_AIRCRAFT
	simObjectTypeAircraft = 2
	// Radius to search, metres. 40 nm is comfortably beyond the 12 nm the
	// traffic page can show, so targets are already known when they come in range.
	trafficRadiusMetres = 74000
)

// The traffic fields, in the order the definition adds them.
var trafficVars = []simvar{
	{"PLANE LATITUDE", "degrees", 1, ""},
	{"PLANE LONGITUDE", "degrees", 1, ""},
	{"PLANE ALTITUDE", "feet", 1, ""},
	{"VERTICAL SPEED", "feet per minute", 1, ""},
	{"PLANE HEADING DEGREES TRUE", "degrees", 1, ""},
	{"AIRSPEED TRUE", "knots", 1, ""},
	{"SIM ON GROUND", "bool", 1, ""},
}

// One AI aircraft, as reported.
type trafficReport struct {
	id       uint32
	lat, lon float64
	altFt    float64
	vsFpm    float64
	headDeg  float64
	speedKt  float64
	onGround bool
}

type simConnect struct {
	handle uintptr
	dll    *syscall.LazyDLL

	open                    *syscall.LazyProc
	closeProc               *syscall.LazyProc
	addToDataDefinition     *syscall.LazyProc
	requestDataOnObject     *syscall.LazyProc
	requestDataOnObjectType *syscall.LazyProc
	getNextDispatch         *syscall.LazyProc
	mapClientEvent          *syscall.LazyProc
	transmitClientEvent     *syscall.LazyProc

	// Facility data — airport diagrams and airport information. See the
	// facility section at the foot of this file.
	addToFacilityDefinition *syscall.LazyProc
	requestFacilityData     *syscall.LazyProc

	// What each outgoing call was for, keyed by SimConnect's send ID. An
	// exception reports the send ID of the call that caused it; without this the
	// number is unactionable and diagnosis is guesswork.
	sends       map[uint32]string
	sendsMu     sync.Mutex
	getLastSent *syscall.LazyProc

	// The facility calls behind those send IDs, so an exception can be turned
	// into an action rather than only into a message: a rejected field name
	// disables that field, and a rejected request fails the airport it named.
	facSends map[uint32]facilitySend
	facDef   *facilityDefinition
	fac      *facilityService

	// Event IDs already mapped, so each name is registered once.
	events       map[string]uint32
	trafficSweep uint32
	eventsMu     sync.Mutex
	nextID       uint32
}

// SIMCONNECT_GROUP_PRIORITY_HIGHEST — the priority a client event is sent at.
const groupPriorityHighest = 1

// transmit sends a simulator key event by name, mapping it on first use.
//
// Writes go through key events rather than SetDataOnSimObject because that is
// what the simulator exposes for these: HEADING_BUG_SET, AP_ALT_VAR_SET_ENGLISH
// and the autopilot mode keys are events, not settable variables. Trying to poke
// them as data silently does nothing, which is a long afternoon to diagnose.
// note records what the most recent call was for, so an exception can name it.
func (sc *simConnect) note(what string) {
	var id uint32
	r, _, _ := sc.getLastSent.Call(sc.handle, uintptr(unsafe.Pointer(&id)))
	if int32(r) < 0 {
		return
	}
	sc.sendsMu.Lock()
	// Bounded, so a long session cannot grow this without limit.
	if len(sc.sends) > 512 {
		sc.sends = map[uint32]string{}
	}
	sc.sends[id] = what
	sc.sendsMu.Unlock()
}

func (sc *simConnect) describeSend(id uint32) string {
	sc.sendsMu.Lock()
	defer sc.sendsMu.Unlock()
	if what, ok := sc.sends[id]; ok {
		return what
	}
	return "unknown call"
}

func (sc *simConnect) transmit(event string, value int32) error {
	sc.eventsMu.Lock()
	id, known := sc.events[event]
	if !known {
		id = sc.nextID
		sc.nextID++
		sc.events[event] = id
	}
	sc.eventsMu.Unlock()

	if !known {
		name, err := syscall.BytePtrFromString(event)
		if err != nil {
			return err
		}
		r, _, _ := sc.mapClientEvent.Call(
			sc.handle, uintptr(id), uintptr(unsafe.Pointer(name)),
		)
		if int32(r) < 0 {
			return fmt.Errorf("could not map event %s", event)
		}
	}

	r, _, _ := sc.transmitClientEvent.Call(
		sc.handle,
		0, // SIMCONNECT_OBJECT_ID_USER
		uintptr(id),
		uintptr(uint32(value)),
		groupPriorityHighest,
		16, // SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY
	)
	if int32(r) < 0 {
		return fmt.Errorf("could not transmit event %s", event)
	}
	return nil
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
		dll:                     dll,
		open:                    dll.NewProc("SimConnect_Open"),
		closeProc:               dll.NewProc("SimConnect_Close"),
		addToDataDefinition:     dll.NewProc("SimConnect_AddToDataDefinition"),
		requestDataOnObject:     dll.NewProc("SimConnect_RequestDataOnSimObject"),
		requestDataOnObjectType: dll.NewProc("SimConnect_RequestDataOnSimObjectType"),
		getNextDispatch:         dll.NewProc("SimConnect_GetNextDispatch"),
		mapClientEvent:          dll.NewProc("SimConnect_MapClientEventToSimEvent"),
		getLastSent:             dll.NewProc("SimConnect_GetLastSentPacketID"),
		sends:                   map[uint32]string{},
		transmitClientEvent:     dll.NewProc("SimConnect_TransmitClientEvent"),
		events:                  map[string]uint32{},
		nextID:                  1000, // clear of the data-request IDs

		addToFacilityDefinition: dll.NewProc("SimConnect_AddToFacilityDefinition"),
		requestFacilityData:     dll.NewProc("SimConnect_RequestFacilityData"),
		facSends:                map[uint32]facilitySend{},
		facDef:                  buildFacilityDefinition(),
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

// defineTraffic builds the second data definition, for AI aircraft.
func (sc *simConnect) defineTraffic() error {
	for _, v := range trafficVars {
		name, err := syscall.BytePtrFromString(v.name)
		if err != nil {
			return err
		}
		unit, err := syscall.BytePtrFromString(v.unit)
		if err != nil {
			return err
		}
		// The SAME argument list as define(), and it has to be. The C++ header
		// defaults DatumType to SIMCONNECT_DATATYPE_FLOAT64, but a default
		// argument is a compile-time convenience in the caller's translation unit
		// and does not exist across a DLL boundary: passing 0 here passes
		// SIMCONNECT_DATATYPE_INVALID. The sim then either refuses the definition
		// with exception 36/38 — which arrives asynchronously and is only
		// printed — or sends a datum whose width is not the float64 poll() reads
		// at simObjectDataHead+i*8, which decodes into plausible-looking traffic
		// at impossible positions.
		r, _, _ := sc.addToDataDefinition.Call(
			sc.handle,
			uintptr(trafficDefineID),
			uintptr(unsafe.Pointer(name)),
			uintptr(unsafe.Pointer(unit)),
			uintptr(dataTypeFloat64),
			0,          // fEpsilon
			0xFFFFFFFF, // DatumID: unused
		)
		if int32(r) < 0 {
			return fmt.Errorf("could not define traffic var %q", v.name)
		}
		sc.note(fmt.Sprintf("AddToDataDefinition(traffic, %q %q)", v.name, v.unit))
	}
	return nil
}

// requestTraffic asks for every AI aircraft within range, once.
//
// This is a *poll*, not a subscription: RequestDataOnSimObjectType answers with
// one message per object found and then stops, so it has to be re-asked. Own
// aircraft data uses the subscription form instead, which is why traffic needed a
// second request path rather than more fields on the first.
func (sc *simConnect) requestTraffic() error {
	// Next ID in the ring.
	sc.trafficSweep++
	id := trafficRequestBase + (sc.trafficSweep % trafficRequestRing)
	r, _, _ := sc.requestDataOnObjectType.Call(
		sc.handle,
		uintptr(id),
		uintptr(trafficDefineID),
		uintptr(trafficRadiusMetres),
		uintptr(simObjectTypeAircraft),
	)
	if int32(r) < 0 {
		return fmt.Errorf("could not request traffic")
	}
	sc.note(fmt.Sprintf("RequestDataOnSimObjectType(traffic, req %d)", id))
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

// pollResult is what one GetNextDispatch call produced.
//
// `idle` is the ONE outcome the caller may sleep on: the dispatch queue was
// empty. Every other outcome — a facility record, an OPEN, a message this file
// does not decode — means a message really was taken off the queue and the next
// one should be taken immediately.
//
// This distinction is load-bearing. The earlier signature returned the same
// "nothing" for an empty queue and for a facility record, so the loop slept
// 500 µs after every one of them: an airport of five thousand records burned
// two and a half seconds of pure sleeping out of a twelve-second budget, and
// because SimConnect delivers ONE FIFO queue, own-aircraft frames sitting behind
// a facility burst waited with it. A frozen instrument that still looks live is
// the worst state this app can enter, and that was a way to enter it while every
// other part of the bridge was working.
type pollResult struct {
	values    []float64      // own-aircraft frame; nil for everything else
	target    *trafficReport // one AI aircraft
	sweepDone bool           // the traffic sweep finished with this message
	idle      bool
}

// poll takes the next message off the dispatch queue, if there is one.
func (sc *simConnect) poll() (pollResult, error) {
	var ptr uintptr
	var size uint32
	r, _, _ := sc.getNextDispatch.Call(
		sc.handle,
		uintptr(unsafe.Pointer(&ptr)),
		uintptr(unsafe.Pointer(&size)),
	)
	if int32(r) < 0 || ptr == 0 {
		return pollResult{idle: true}, nil // nothing pending; not an error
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
		return pollResult{values: values}, nil
	case recvIDSimObjectByType:
		// Same struct as SIMOBJECT_DATA, so the payload sits at the same offset;
		// dwObjectID at +16 is what makes each target identifiable between polls.
		objectID := *(*uint32)(unsafe.Add(base, 16))
		field := func(i int) float64 {
			return *(*float64)(unsafe.Add(base, simObjectDataHead+i*8))
		}
		// The user's own aircraft is returned in this set too. Skipping it is not
		// cosmetic: left in, the display draws a target sitting exactly on top of
		// own-ship, permanently at zero separation, which is an unmissable false
		// traffic advisory.
		// SIMCONNECT_RECV_SIMOBJECT_DATA: dwentrynumber at +28, dwoutof at +32.
		// The sweep is finished when this is the last entry — or immediately when
		// there were none to send, which is how an empty sky arrives.
		entry := *(*uint32)(unsafe.Add(base, 28))
		outOf := *(*uint32)(unsafe.Add(base, 32))
		done := outOf == 0 || entry >= outOf

		if objectID == 1 {
			return pollResult{sweepDone: done}, nil
		}
		return pollResult{
			target: &trafficReport{
				id:       objectID,
				lat:      field(0),
				lon:      field(1),
				altFt:    field(2),
				vsFpm:    field(3),
				headDeg:  field(4),
				speedKt:  field(5),
				onGround: field(6) != 0,
			},
			sweepDone: done,
		}, nil
	case recvIDException:
		code := *(*uint32)(unsafe.Add(base, 12))
		// dwSendID at +16 identifies which call failed, and the index at +20 which
		// datum — both worth printing, because "bad simvar name" was a guess that
		// sent us looking in the wrong place for a duplicate request ID.
		sendID := *(*uint32)(unsafe.Add(base, 16))
		index := *(*uint32)(unsafe.Add(base, 20))
		// A facility exception is actionable rather than merely printable: it
		// names the field or the request that the simulator rejected, so the
		// affected field is switched off and the affected block is failed —
		// alone. Telemetry is untouched either way; that is requirement 6.
		extra := sc.facilityException(sendID, code)
		return pollResult{}, &simError{
			msg: fmt.Sprintf("SimConnect exception %d (index %d) — %s\n  failing call: %s%s",
				code, index, exceptionName(code), sc.describeSend(sendID), extra),
			fatal: false,
		}
	case recvIDQuit:
		return pollResult{}, &simError{msg: "the simulator closed the connection", fatal: true}
	case recvIDOpen:
		return pollResult{}, nil
	default:
		// Everything else. Facility data arrives here, and is recognised by shape
		// rather than by a hard-coded SIMCONNECT_RECV_ID — see consume().
		if sc.fac != nil {
			sc.fac.consume(base, id, size)
		}
	}
	// A message was drained. Not idle — see pollResult.
	return pollResult{}, nil
}

// simError carries whether the condition is fatal. A SimConnect exception is a
// complaint about ONE call; the connection is still up and every other datum is
// still flowing, so killing the bridge over it throws away working telemetry.
// Only a QUIT — the simulator actually going away — ends the run.
type simError struct {
	msg   string
	fatal bool
}

func (e *simError) Error() string { return e.msg }

func isFatal(err error) bool {
	var se *simError
	if errors.As(err, &se) {
		return se.fatal
	}
	return true
}

// exceptionName turns the codes that actually come up into something actionable.
func exceptionName(code uint32) string {
	switch code {
	case 3:
		return "unrecognized ID"
	case 7:
		return "simvar name or unit not recognised"
	case 12:
		return "too many requests"
	case 26:
		return "already subscribed"
	case 28:
		return "data definition error"
	case 29:
		return "duplicate ID — a request was re-issued while still outstanding"
	case 31:
		return "out of bounds"
	case 32:
		return "already created"
	case 36:
		return "invalid data type"
	case 37:
		return "invalid data size"
	case 38:
		return "invalid data error"
	default:
		return "see SIMCONNECT_EXCEPTION"
	}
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
	fmt.Fprintf(&b, "XADC%s,%.1f,%.0f,%.0f,%.2f,%.1f,%.3f,%.1f,%.0f,%.0f\n",
		suffix, v[iIASKt], v[iIndicatedAltFt], v[iVSFpm],
		v[iKollsmanInHg], v[iOATC], v[iBall], v[iTASKt],
		v[iWindDirDeg], v[iWindKt])

	// XVOR carries what the bearing pointers need. Sent every cycle so a station
	// coming into or going out of range is reflected promptly; the has-nav flags
	// are what let the app draw "NO DATA" rather than a stale needle.
	fmt.Fprintf(&b, "XVOR%s,%.0f,%.1f,%.1f,%.0f,%.1f,%.1f\n",
		suffix,
		v[iNav1HasNav], v[iNav1Radial], v[iNav1DME],
		v[iNav2HasNav], v[iNav2Radial], v[iNav2DME])

	// XSET reports what the simulator currently has set, so the display can
	// follow changes made anywhere else. The app treats a value that differs from
	// what it last sent as the sim having won the race, and adopts it.
	fmt.Fprintf(&b, "XSET%s,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.2f\n",
		suffix,
		v[iCom1Act], v[iCom1Sby], v[iCom2Act], v[iCom2Sby],
		v[iNav1Act], v[iNav1Sby], v[iNav2Act], v[iNav2Sby],
		norm360(v[iHdgBug]), v[iAltSel], norm360(v[iObs1]),
		v[iKollsmanInHg])

	// XAFCS reports the autopilot's actual mode state, so the status box shows
	// what is flying the aeroplane rather than what the app last asked for.
	fmt.Fprintf(&b, "XAFCS%s,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
		suffix,
		v[iApMaster], v[iFdActive], v[iYawDamper],
		v[iApHdg], v[iApNav], v[iApApr], v[iApBc], v[iApGs],
		v[iApPit], v[iApAlt], v[iApVs], v[iApFlc],
		v[iApVsVar], v[iApIasVar],
		v[iGpsDrivesNav], v[iNav1HasLoc])
	// Engine indication. Sent alongside the flight data at the same rate; the
	// pane is read at a glance rather than scanned, but a stale engine gauge is
	// no better than a stale airspeed tape.
	fmt.Fprintf(&b, "XEIS%s,%.0f,%.1f,%.1f,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.0f,%.1f,%.1f,%.0f,%.0f\n",
		suffix, v[iRPM], v[iFuelFlow], v[iOilPress], v[iOilTemp], v[iEGT],
		v[iVacuum], v[iFuelLeft], v[iFuelRight], v[iVolts], v[iAmps], v[iEngHours],
		v[iManifold], v[iCHT], v[iPctPower])
	return b.String()
}

// trafficSentences renders the current traffic set as ForeFlight XTRAFFIC lines.
//
// XTRAFFIC<suffix>,<id>,<lat>,<lon>,<alt ft>,<vs fpm>,<airborne>,<heading>,
//
//	<speed kt>,<callsign>
//
// Callsign is left empty: SimConnect returns it as a string, which this
// definition-of-doubles channel cannot carry, and a fabricated tail number on a
// traffic display would be worse than none.
func trafficSentences(traffic map[uint32]*trafficReport, suffix string) string {
	if len(traffic) == 0 {
		return ""
	}
	var b strings.Builder
	for _, t := range traffic {
		airborne := 1
		if t.onGround {
			airborne = 0
		}
		fmt.Fprintf(&b, "XTRAFFIC%s,%d,%.6f,%.6f,%.0f,%.0f,%d,%.0f,%.0f,\n",
			suffix, t.id, t.lat, t.lon, t.altFt, t.vsFpm, airborne,
			norm360(t.headDeg), t.speedKt)
	}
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
	airport := flag.String("airport", "", "extract one airport, print the JSON and exit — the way to check the facility field tables")
	noFacility := flag.Bool("no-facility", false, "do not serve airport data on TCP 49005")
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
	if err := sc.defineTraffic(); err != nil {
		fmt.Fprintln(os.Stderr, "\n"+err.Error())
		pause()
		os.Exit(1)
	}
	// Airport data is an extra, so a failure here is reported and stepped over.
	// Losing a taxi diagram must never cost the flight instruments.
	if err := sc.defineFacilities(); err != nil {
		fmt.Fprintln(os.Stderr, "airport data unavailable:", err)
		sc.facDef = nil
	}
	if err := sc.request(); err != nil {
		fmt.Fprintln(os.Stderr, "\n"+err.Error())
		pause()
		os.Exit(1)
	}

	// Delivery socket.
	//
	// -to is the proven-smooth path and is left exactly as it was: a connected
	// unicast socket to the address the user gave. The default path is the new
	// one — see the discovery section at the top of the file for why broadcast
	// alone is not good enough over Wi-Fi. It starts by broadcasting, and the
	// instant a device announces itself it switches to unicasting straight to
	// that device, which is the same smooth path as -to but without anyone
	// having to find and type an IP.
	var send func(payload string)

	switch {
	case *dump || *watch || *airport != "":
		// No socket; the loop prints instead of sending.

	case *to != "":
		addr := &net.UDPAddr{IP: net.ParseIP(*to), Port: *port}
		conn, err := net.DialUDP("udp", nil, addr)
		if err != nil {
			fmt.Fprintln(os.Stderr, "could not open UDP socket:", err)
			pause()
			os.Exit(1)
		}
		defer conn.Close()
		send = func(p string) { conn.Write([]byte(p)) }

	default:
		sock, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4zero, Port: 0})
		if err != nil {
			fmt.Fprintln(os.Stderr, "could not open UDP socket:", err)
			pause()
			os.Exit(1)
		}
		defer sock.Close()
		// Permit the limited-broadcast bootstrap.
		if rc, cerr := sock.SyscallConn(); cerr == nil {
			rc.Control(func(fd uintptr) {
				syscall.SetsockoptInt(syscall.Handle(fd), syscall.SOL_SOCKET, syscall.SO_BROADCAST, 1)
			})
		}

		reg := newRegistry()
		go listenForDevices(reg)
		go listenForCommands(sc)

		bcast := &net.UDPAddr{IP: net.IPv4bcast, Port: *port}
		var targets []*net.UDPAddr
		var refreshed time.Time
		broadcasting := true

		send = func(p string) {
			payload := []byte(p)
			now := time.Now()
			// Refresh the target list about once a second; the hot path just
			// reuses it. Recomputing every packet would lock the registry 30
			// times a second to no benefit.
			if now.Sub(refreshed) >= time.Second {
				live := reg.live(now)
				targets = targets[:0]
				for _, ip := range live {
					targets = append(targets, &net.UDPAddr{IP: net.ParseIP(ip), Port: *port})
				}
				refreshed = now
				switch {
				case len(targets) == 0 && !broadcasting:
					broadcasting = true
					fmt.Println("  no devices known — broadcasting")
				case len(targets) > 0 && broadcasting:
					broadcasting = false
				}
			}
			// A known device is fed by unicast; that is the whole fix. Only when
			// none is known do we fall back to the choppy broadcast bootstrap.
			if len(targets) == 0 {
				sock.WriteToUDP(payload, bcast)
				return
			}
			for _, addr := range targets {
				sock.WriteToUDP(payload, addr)
			}
		}
	}

	// Airport data. The service exists whenever the definitions were accepted;
	// only the HTTP listener is conditional, because -dump/-watch/-airport are
	// diagnostics that should not open a port.
	var oneShot chan facilityResult
	if sc.facDef != nil {
		sc.fac = newFacilityService()
		if *airport != "" {
			oneShot = make(chan facilityResult, 1)
			sc.fac.jobs <- &facilityJob{
				icao:    strings.ToUpper(*airport),
				refresh: true, // -airport is a check of the live extraction, never of the cache
				raw:     true,
				reply:   oneShot,
			}
		} else if !*noFacility && !*dump && !*watch {
			sc.fac.serve()
		}
	}

	switch {
	case *airport != "":
		fmt.Printf("Extracting %s. This asks the simulator for the whole airport once.\n", strings.ToUpper(*airport))
	case *dump || *watch:
		fmt.Println("Reading. Ctrl-C to stop.")
	case *to != "":
		fmt.Printf("Sending to %s:%d, up to %.0f Hz.\n", *to, *port, *rate)
	default:
		fmt.Printf("Broadcasting on UDP %d until a device answers, then unicasting to it (up to %.0f Hz).\n", *port, *rate)
		fmt.Println("Devices on this network running the app are found automatically — no IP to type.")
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

	// Traffic is polled, not subscribed, so it needs re-asking. 1 Hz matches how
	// often ADS-B targets actually update; faster would be churn.
	traffic := map[uint32]*trafficReport{}
	sweep := map[uint32]*trafficReport{}
	var lastTrafficPoll time.Time
	sweepInFlight := false

	for {
		// Airport extraction is driven from here, and only from here: SimConnect
		// is not thread-safe and the handle belongs to this loop, so the HTTP
		// goroutines hand work over on a channel and never touch it themselves.
		sc.stepFacility(time.Now())
		if oneShot != nil {
			select {
			case res := <-oneShot:
				printFacilityResult(res)
				// The disk write runs on a goroutine so it cannot stall this loop;
				// a run that exits immediately has to wait for it.
				sc.fac.waitForWrites()
				return
			default:
			}
		}

		// Only ask again once the previous sweep has finished.
		//
		// Re-issuing the same request ID while one is still outstanding is what
		// raised SimConnect exception 29 (DUPLICATE_ID): a 1 Hz timer fired the
		// next sweep while the previous was still delivering its objects. The
		// 5 s escape hatch covers a completion message that never arrives, so a
		// lost packet cannot wedge traffic off permanently.
		if !sweepInFlight || time.Since(lastTrafficPoll) > 5*time.Second {
			if time.Since(lastTrafficPoll) >= time.Second {
				sweep = map[uint32]*trafficReport{}
				if err := sc.requestTraffic(); err != nil {
					fmt.Fprintln(os.Stderr, err)
				}
				lastTrafficPoll = time.Now()
				sweepInFlight = true
			}
		}

		res, err := sc.poll()
		if err != nil {
			fmt.Fprintln(os.Stderr, err)
			if isFatal(err) {
				pause()
				return
			}
			// Recoverable: the connection is fine and the rest of the data is
			// still arriving. Treat it as a finished sweep so traffic cannot wedge
			// waiting for a completion that will never come.
			sweepInFlight = false
			continue
		}
		if res.target != nil {
			sweep[res.target.id] = res.target
		}
		if res.sweepDone {
			// The completed sweep replaces the published set, so an aircraft that
			// has left the area disappears rather than lingering at its last
			// position. Swapping only on completion means a half-delivered sweep is
			// never shown.
			traffic = sweep
			sweepInFlight = false
		}
		if res.target != nil {
			continue
		}
		if res.values == nil {
			// Sleep ONLY when the queue was actually empty. A facility record is a
			// message that was drained, and sleeping after each one throttles the
			// whole dispatch queue — telemetry included — to 2000 messages a
			// second. See pollResult.
			if res.idle {
				time.Sleep(500 * time.Microsecond)
			}
			continue
		}
		latest = res.values
		received++
		if sc.fac != nil {
			// What /health reports as "sim": the simulator is delivering frames.
			// A bridge that is up but receiving nothing is a state the app has to
			// be able to tell apart from a bridge it cannot reach.
			sc.fac.lastSample.Store(time.Now().UnixNano())
		}

		if *airport != "" {
			// The extraction is the whole job; telemetry is only being drained so
			// the dispatch queue keeps moving.
			continue
		}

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
		send(sentences(latest, *suffix) + trafficSentences(traffic, *suffix))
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

// ---------------------------------------------------------------------------
// Facility data — the SafeTaxi diagram and the airport information page
//
// What this is
// ------------
// SimConnect's Facility Data API answers a different kind of question from the
// simvar table above: not "what is the aeroplane doing" thirty times a second,
// but "what is this airport" once. The taxi network at a large field is a few
// hundred kilobytes and it does not change while the simulator is running, so
// it must not go anywhere near the telemetry loop. It is extracted once per
// ICAO, cached in memory and on disk, and served over a read-only HTTP
// endpoint on TCP 49005 — one more direction, one more port, matching the
// discipline already in this file (49002 out, 49003 discovery, 49004 in).
//
// Why HTTP and not more UDP
// -------------------------
// A 400 KB airport is ~300 datagrams. Doing that over UDP means fragment IDs, a
// completion bitmap, NAKs, retransmission and a reassembly timeout — TCP, badly
// — inside a component that cannot be tested here. It would also be
// undebuggable: curl cannot speak it, so diagnosing a bad airport would need a
// second tool written on the far side of a machine boundary. `net/http` is
// stdlib, so the single-exe-no-dependencies property survives intact, and
// `curl http://<pc>:49005/airport/KSFO | jq` works from any machine on the LAN.
//
// UNVERIFIED — read this before trusting a diagram
// ------------------------------------------------
// None of what follows has been run against a simulator. Three things are
// inferred from the SDK documentation rather than observed, and each has an
// explicit mitigation in the code:
//
//  1. FIELD NAMES AND TYPES. `SimConnect_AddToFacilityDefinition` takes a name
//     and no type; the type is whatever the SDK decided. A single wrong name is
//     rejected asynchronously and would otherwise SHIFT every field after it,
//     silently. So: every call is registered with note(), the exception handler
//     switches the offending field off by name, and every record is length-
//     checked against the layout before it is decoded. A wrong name degrades to
//     a missing field; a wrong type degrades to a named warning and a dropped
//     block. Neither can corrupt a neighbour.
//
//  2. SIMCONNECT_FACILITY_DATA_TYPE AND THE RECV IDs. Both are enums whose
//     numeric values differ across SDK versions and neither can be checked from
//     here. Neither is hard-coded. The recv IDs are learned at runtime by shape:
//     a message carrying the outstanding facility request ID at offset 12 is
//     facility data, and one whose whole size is 16 bytes is the END marker.
//     The Type field is used only as an OPAQUE GROUP KEY — records sharing a
//     Type are the same block, whatever that number means — and which block it
//     is comes from evidence this file can check: the record's own length
//     against the declared layout, and the list size against the count the
//     AIRPORT record declared. The observed values are printed once and carried
//     in `?raw=1`, so they stop being a mystery after the first run.
//
//  3. THE TAXI FRAME. TAXI_POINT positions arrive as BIAS_X / BIAS_Z metres from
//     the airport reference; which way Z points is exactly the class of thing
//     that cost this project a debugging session over MSFS reporting pitch
//     positive nose-down. So the bridge checks itself: RUNWAY-type taxi paths
//     must lie along the runway rectangles that the RUNWAY block gives in
//     latitude and longitude. All four sign combinations are scored and a
//     warning names the winner if it is not the assumed one.
//
// What is NOT here, and cannot be
// -------------------------------
// Apron polygons, Hot Spots, buildings and control-tower landmarks. The Facility
// Data API has no block for any of them — they live in scenery BGL geometry. The
// nearest honest substitute is the union of PARKING-type taxi ribbons and the
// parking circles, which is genuinely what the simulator holds. Nothing here
// fabricates a shape it does not have a source for.
// ---------------------------------------------------------------------------

const (
	// Bulk pull. One direction per port, so a stray packet can never be mistaken
	// for the other kind — the same rule the UDP ports already follow.
	facilityPort = 49005

	// Version of the JSON document below. The app refuses a schema it does not
	// understand rather than drawing pavement it has guessed at.
	facilitySchema = 1

	// Bumped for the single-definition airport request. A cached document records
	// which bridge produced it, and documents from 0.4.0 were extracted by the
	// per-block request that the simulator refused outright.
	bridgeVersion = "g1000-bridge 0.4.2"

	// Request IDs. 1 is own-aircraft and 200–207 is the traffic ring, so these
	// start well clear of both. One per airport now, never reused within a
	// session, because re-issuing a live ID is what raised DUPLICATE_ID before.
	facilityRequestBase = 300

	// The one facility definition ID. 1 is telemetry, 2 is traffic.
	facilityDefineBase = 10

	// SIMCONNECT_RECV_FACILITY_DATA: SIMCONNECT_RECV (dwSize, dwVersion, dwID =
	// 12 bytes) then UserRequestId, UniqueRequestId, ParentUniqueRequestId, Type,
	// IsListItem, ItemIndex, ListSize — seven DWORDs — before the payload.
	facilityDataHead = 40

	// SIMCONNECT_RECV_FACILITY_DATA_END is the 12-byte header plus a single
	// RequestId, and is the only facility message that can be this small: the
	// smallest data record here is the airport root, at 40 + 8.
	facilityEndSize = 16

	// How long one airport may take. Generous, because a big international is
	// several thousand messages interleaved with the 30 Hz stream; if it expires
	// the request is answered 504 rather than served half-drawn.
	facilityTimeout = 12 * time.Second

	// How long an ICAO the simulator did not recognise stays "not there". Without
	// this, an aircraft parked next to a field the scenery has never heard of
	// re-asks on every position update.
	facilityMissTTL = 10 * time.Minute
)

// ---------------------------------------------------------------------------
// The facility definition
//
// SimConnect builds a definition from a stream of tokens and returns one message
// per record, with that record's fields packed in the order they were added.
//
// ONE DEFINITION, ONE REQUEST. This is not a preference; it is what the API
// accepts. The SDK page for SimConnect_AddToFacilityDefinition builds the parent
// and every child into a single definition and makes a single request:
//
//	AddToFacilityDefinition(h, DEF, "OPEN AIRPORT");
//	AddToFacilityDefinition(h, DEF, "A");            // airport fields
//	AddToFacilityDefinition(h, DEF, "OPEN RUNWAY");
//	AddToFacilityDefinition(h, DEF, "a");            // runway fields
//	AddToFacilityDefinition(h, DEF, "CLOSE RUNWAY");
//	AddToFacilityDefinition(h, DEF, "CLOSE AIRPORT");
//	RequestFacilityData(h, DEF, 123, "LFPG");        // ONE request
//
// and states the rule this file previously broke: "For every member that you
// open you must have a corresponding close, otherwise you will have an error."
// An earlier version registered one definition per child block and issued one
// request per block. Against a live simulator every child request was refused
// with an exception while the parent-only one was accepted — the shape below is
// the fix, diagnosed at K3CK.
//
// The other rule shaping the tables is defensive:
//
//   - WIDEST FIELDS FIRST, STRINGS LAST. Ordering doubles, then floats and ints,
//     then char arrays makes a tightly packed layout and a naturally aligned one
//     identical, so it does not matter which the SDK produces. It also puts the
//     one field whose width is a guess — the trailing string — where a wrong
//     guess can be corrected from the record's own length instead of shifting
//     everything after it.
//
// One definition means a bad field name can no longer be isolated by failing its
// block's request, because there is no longer a request per block. The isolation
// that remains is per FIELD and it is the one that matters: SimConnect rejects
// the offending token alone, facilityException switches that field off by name,
// and every other field in every block still decodes. Those rejections arrive
// before any facility record does — the definition is built at startup, the
// simulator queues its complaints in order, and the dispatch loop drains them
// before the first RequestFacilityData is answered.
//
// Only fields the two features actually need are requested. Every extra field is
// another name that can be wrong.
// ---------------------------------------------------------------------------

type fieldKind uint8

const (
	fF64 fieldKind = iota
	fF32
	fI32
	fStr
)

type facField struct {
	name string
	kind fieldKind
	size int // bytes on the wire; for fStr, the declared char-array length

	// Set when SimConnect complained about this name. The field is then skipped
	// in every subsequent decode, which turns "one bad name corrupts the record"
	// into "one value is missing".
	rejected bool
}

func fld(name string, kind fieldKind, size int) *facField {
	return &facField{name: name, kind: kind, size: size}
}

// facilityDefinition is the single definition: the AIRPORT parent, its own
// scalars, and every child block nested inside it.
type facilityDefinition struct {
	id uint32 // SimConnect definition ID, assigned in defineFacilities

	root      []*facField
	rootIndex map[string]int

	// In the order they are opened, which is the order the SDK returns them.
	children []*facilityChild
}

// facilityChild is one OPEN <BLOCK> … CLOSE <BLOCK> group inside that
// definition.
type facilityChild struct {
	block  string
	fields []*facField
	index  map[string]int

	// The AIRPORT-root field that declares how many of these the airport has.
	// It is what separates two blocks of identical record width — TAXI_PARKING
	// and TAXI_PATH are both 28 bytes — see facilityExtraction.assign.
	countField string
}

func blockLabel(block string) string {
	if block == "" {
		return "AIRPORT"
	}
	return "AIRPORT/" + block
}

// The airport's own scalars, which arrive as the one record whose
// ParentUniqueRequestId is zero.
func airportFields() []*facField {
	return []*facField{
		fld("LATITUDE", fF64, 8),
		fld("LONGITUDE", fF64, 8),
		fld("ALTITUDE", fF64, 8),
		fld("TOWER_LATITUDE", fF64, 8),
		fld("TOWER_LONGITUDE", fF64, 8),
		fld("TOWER_ALTITUDE", fF64, 8),
		fld("MAGVAR", fF32, 4),
		// Declared counts. Worth the eight extra names on their own: comparing
		// them against what actually arrived is the only way to tell a complete
		// extraction from one that stopped early, and a taxi diagram that is
		// missing a third of its pavement looks exactly like a complete one.
		fld("N_RUNWAYS", fI32, 4),
		fld("N_FREQUENCIES", fI32, 4),
		fld("N_HELIPADS", fI32, 4),
		fld("N_TAXI_POINTS", fI32, 4),
		fld("N_TAXI_PARKINGS", fI32, 4),
		fld("N_TAXI_PATHS", fI32, 4),
		fld("N_TAXI_NAMES", fI32, 4),
		fld("ICAO", fStr, 8),
		fld("REGION", fStr, 8),
		fld("NAME64", fStr, 64),
	}
}

func buildFacilityDefinition() *facilityDefinition {
	d := &facilityDefinition{root: airportFields(), children: []*facilityChild{
		{block: "RUNWAY", countField: "N_RUNWAYS", fields: []*facField{
			fld("LATITUDE", fF64, 8), // runway CENTRE, not a threshold
			fld("LONGITUDE", fF64, 8),
			fld("ALTITUDE", fF64, 8),
			fld("HEADING", fF32, 4), // degrees TRUE, of the primary end
			fld("LENGTH", fF32, 4),
			fld("WIDTH", fF32, 4),
			fld("PATTERN_ALTITUDE", fF32, 4),
			fld("SLOPE", fF32, 4),
			fld("SURFACE", fI32, 4),
			fld("PRIMARY_NUMBER", fI32, 4),
			fld("PRIMARY_DESIGNATOR", fI32, 4),
			fld("SECONDARY_NUMBER", fI32, 4),
			fld("SECONDARY_DESIGNATOR", fI32, 4),
			fld("PRIMARY_ILS_ICAO", fStr, 8),
			fld("SECONDARY_ILS_ICAO", fStr, 8),
		}},

		{block: "FREQUENCY", countField: "N_FREQUENCIES", fields: []*facField{
			fld("FREQUENCY", fI32, 4), // Hz
			fld("TYPE", fI32, 4),
			fld("NAME", fStr, 64),
		}},

		{block: "HELIPAD", countField: "N_HELIPADS", fields: []*facField{
			fld("LATITUDE", fF64, 8),
			fld("LONGITUDE", fF64, 8),
			fld("ALTITUDE", fF64, 8),
			fld("HEADING", fF32, 4),
			fld("LENGTH", fF32, 4),
			fld("WIDTH", fF32, 4),
			fld("SURFACE", fI32, 4),
			fld("TYPE", fI32, 4),
		}},

		{block: "TAXI_POINT", countField: "N_TAXI_POINTS", fields: []*facField{
			fld("BIAS_X", fF32, 4), // metres from the airport reference
			fld("BIAS_Z", fF32, 4),
			fld("TYPE", fI32, 4),
			fld("ORIENTATION", fI32, 4),
		}},

		{block: "TAXI_PARKING", countField: "N_TAXI_PARKINGS", fields: []*facField{
			fld("BIAS_X", fF32, 4),
			fld("BIAS_Z", fF32, 4),
			fld("HEADING", fF32, 4),
			fld("RADIUS", fF32, 4),
			fld("TYPE", fI32, 4),
			fld("NAME", fI32, 4), // an ENUM, not a string: GATE, GATE_A, DOCK…
			fld("NUMBER", fI32, 4),
		}},

		{block: "TAXI_PATH", countField: "N_TAXI_PATHS", fields: []*facField{
			fld("WIDTH", fF32, 4),
			fld("TYPE", fI32, 4),
			fld("START", fI32, 4),
			fld("END", fI32, 4),
			fld("NAME_INDEX", fI32, 4),
			// RUNWAY_-prefixed, and only meaningful when TYPE is RUNWAY.
			// Declared as NUMBER/DESIGNATOR first, which SimConnect rejected with
			// exception 20 — the node's own names carry the prefix.
			fld("RUNWAY_NUMBER", fI32, 4),
			fld("RUNWAY_DESIGNATOR", fI32, 4),
			// TAXI_PATH has no SURFACE field. It was declared here and rejected;
			// pavement surface is a RUNWAY property, not a path one.
		}},

		{block: "TAXI_NAME", countField: "N_TAXI_NAMES", fields: []*facField{
			// The only field in the block, so its declared width does not have to
			// be right: a lone trailing string is resized from the record length.
			fld("NAME", fStr, 32),
		}},
	}}
	d.rootIndex = indexFields(d.root)
	for _, c := range d.children {
		c.index = indexFields(c.fields)
	}
	return d
}

func indexFields(fs []*facField) map[string]int {
	m := make(map[string]int, len(fs))
	for i, f := range fs {
		m[f.name] = i
	}
	return m
}

// ---------------------------------------------------------------------------
// SimConnect calls
// ---------------------------------------------------------------------------

// facilitySend records what one outgoing facility call was for, so an exception
// naming its send ID can be acted on rather than only printed.
type facilitySend struct {
	field   *facField // AddToFacilityDefinition
	request uint32    // RequestFacilityData
}

func (sc *simConnect) noteFacility(what string, info facilitySend) {
	var id uint32
	r, _, _ := sc.getLastSent.Call(sc.handle, uintptr(unsafe.Pointer(&id)))
	if int32(r) < 0 {
		return
	}
	sc.sendsMu.Lock()
	if len(sc.sends) > 512 {
		sc.sends = map[uint32]string{}
	}
	if len(sc.facSends) > 4096 {
		sc.facSends = map[uint32]facilitySend{}
	}
	sc.sends[id] = what
	sc.facSends[id] = info
	sc.sendsMu.Unlock()
}

// facilityException turns a SimConnect complaint into a repair, and returns the
// line to append to the printed message.
//
// This is the mechanism that makes an unverified field table survivable. A name
// the SDK does not know is reported asynchronously, long after the call; without
// this the field would still be missing from every record and every field after
// it would decode one slot out of place.
func (sc *simConnect) facilityException(sendID, code uint32) string {
	sc.sendsMu.Lock()
	info, ok := sc.facSends[sendID]
	sc.sendsMu.Unlock()
	if !ok {
		return ""
	}
	switch {
	case info.field != nil:
		if info.field.rejected {
			return ""
		}
		info.field.rejected = true
		return fmt.Sprintf("\n  → facility field %q switched off for this session; "+
			"every other field still decodes", info.field.name)
	case info.request != 0 && sc.fac != nil:
		// There is one request per airport now, so a refused request is the whole
		// airport and there is no sibling block left to isolate it from. Saying so
		// plainly beats the old message, which implied the rest would still arrive.
		icao := sc.fac.failRequest(info.request, exceptionName(code))
		if icao == "" {
			return ""
		}
		return fmt.Sprintf("\n  → the %s request failed; no airport will be served for it. "+
			"Telemetry is unaffected", icao)
	}
	return ""
}

func (sc *simConnect) defineFacilities() error {
	if sc.addToFacilityDefinition.Find() != nil || sc.requestFacilityData.Find() != nil {
		return errors.New("this SimConnect.dll has no Facility Data API — " +
			"it predates MSFS. Telemetry is unaffected")
	}
	d := sc.facDef
	if d == nil {
		return errors.New("no facility definition")
	}
	d.id = facilityDefineBase

	// scope names the block a token belongs to, purely so an exception can be
	// read without counting lines.
	scope := "AIRPORT"
	add := func(token string, f *facField) error {
		name, err := syscall.BytePtrFromString(token)
		if err != nil {
			return err
		}
		r, _, _ := sc.addToFacilityDefinition.Call(
			sc.handle, uintptr(d.id), uintptr(unsafe.Pointer(name)),
		)
		if int32(r) < 0 {
			return fmt.Errorf("AddToFacilityDefinition(%s, %q) failed (0x%X)",
				scope, token, uint32(r))
		}
		sc.noteFacility(
			fmt.Sprintf("AddToFacilityDefinition(%s, %q)", scope, token),
			facilitySend{field: f})
		return nil
	}

	// The shape the SDK documents: open the parent, add its fields, then open,
	// fill and close each child in turn, and close the parent last. Every OPEN
	// has its matching CLOSE — the SDK says an unbalanced definition is an error.
	if err := add("OPEN AIRPORT", nil); err != nil {
		return err
	}
	for _, f := range d.root {
		if err := add(f.name, f); err != nil {
			return err
		}
	}
	for _, c := range d.children {
		scope = blockLabel(c.block)
		if err := add("OPEN "+c.block, nil); err != nil {
			return err
		}
		for _, f := range c.fields {
			if err := add(f.name, f); err != nil {
				return err
			}
		}
		if err := add("CLOSE "+c.block, nil); err != nil {
			return err
		}
	}
	scope = "AIRPORT"
	return add("CLOSE AIRPORT", nil)
}

// requestFacility asks for one airport — the parent and every child block, in
// the one request the API expects.
//
// The region argument is left empty, which asks SimConnect to match on ICAO
// alone. Idents repeat worldwide, so the region that comes back in the AIRPORT
// record is carried in the document — an app showing a diagram for the wrong
// continent's KSFO should be able to say so.
func (sc *simConnect) requestFacility(defID, reqID uint32, icao string) error {
	ident, err := syscall.BytePtrFromString(icao)
	if err != nil {
		return err
	}
	region, err := syscall.BytePtrFromString("")
	if err != nil {
		return err
	}
	r, _, _ := sc.requestFacilityData.Call(
		sc.handle,
		uintptr(defID),
		uintptr(reqID),
		uintptr(unsafe.Pointer(ident)),
		uintptr(unsafe.Pointer(region)),
	)
	if int32(r) < 0 {
		return fmt.Errorf("RequestFacilityData(%s, def %d) failed (0x%X)", icao, defID, uint32(r))
	}
	sc.noteFacility(
		fmt.Sprintf("RequestFacilityData(%s, def %d, req %d)", icao, defID, reqID),
		facilitySend{request: reqID})
	return nil
}

// stepFacility advances the extraction. Called once per dispatch-loop iteration
// and ONLY from there: SimConnect is not thread-safe and the handle belongs to
// that loop, so the HTTP goroutines hand work over on a channel and never make a
// call themselves. This is the same accumulate-then-publish shape the traffic
// sweep uses, for the same reason.
func (sc *simConnect) stepFacility(now time.Time) {
	f := sc.fac
	if f == nil {
		return
	}
	if f.active != nil {
		switch {
		case f.active.done:
			f.finish(false)
		case now.Sub(f.active.started) > facilityTimeout:
			f.finish(true)
		}
		return
	}
	select {
	case job := <-f.jobs:
		f.begin(sc, job)
	default:
	}
}

// ---------------------------------------------------------------------------
// Extraction
// ---------------------------------------------------------------------------

type facRecord struct {
	n []float64 // numeric fields, by field index; NaN for a string or a rejected field
	s []string  // string fields, by field index

	// SIMCONNECT_RECV_FACILITY_DATA.ItemIndex — this record's own position in its
	// list. Carried rather than inferred from arrival order, because the TAXI_NAME
	// list is indexed BY TAXI_PATH.NAME_INDEX and an off-by-one there gives every
	// taxiway its neighbour's letter, which is what a pilot reads back.
	item uint32
}

func (r facRecord) num(idx map[string]int, name string) float64 {
	i, ok := idx[name]
	if !ok || i >= len(r.n) {
		return math.NaN()
	}
	return r.n[i]
}

// val is num with "missing" and "not a number" both collapsed to zero.
//
// The infinity case is not theoretical tidiness. Every field width in this file
// is read off the SDK documentation and unverified from this machine, so a wrong
// one decodes an arbitrary bit pattern as a float64 — and encoding/json REFUSES
// to marshal NaN or ±Inf. One such value anywhere in the tree would make
// store()'s marshal fail and renderFacility answer 500, which kills the raw view
// exactly when the raw view is the one diagnostic for a wrong layout.
func (r facRecord) val(idx map[string]int, name string) float64 {
	v := r.num(idx, name)
	if !finite(v) {
		return 0
	}
	return v
}

func finite(v float64) bool { return !math.IsNaN(v) && !math.IsInf(v, 0) }

func (r facRecord) int(idx map[string]int, name string) int {
	return int(r.val(idx, name))
}

func (r facRecord) text(idx map[string]int, name string) string {
	i, ok := idx[name]
	if !ok || i >= len(r.s) {
		return ""
	}
	return r.s[i]
}

// facilityBlock is one block's worth of an airport: the AIRPORT record itself,
// or every record of one child block.
type facilityBlock struct {
	block  string // "" for the airport's own record
	fields []*facField
	index  map[string]int

	// The AIRPORT-root field declaring how many of these there should be; "" for
	// the root block itself.
	countField string

	records []facRecord

	// One warning per distinct problem, not one per record: a wrong layout
	// produces thousands of identical complaints otherwise.
	noted map[string]bool
	warns []string

	// The SIMCONNECT_FACILITY_DATA_TYPE the simulator used for this block, and
	// whether a Type has claimed it. The number is never read as a known enum
	// value — see assign — only used as a group key and reported, so the enum
	// stops being a guess after the first `?raw=1`.
	simType    uint32
	simTypeSet bool
}

func (b *facilityBlock) label() string { return blockLabel(b.block) }

func (b *facilityBlock) note(problem string) {
	if b.noted[problem] {
		return
	}
	b.noted[problem] = true
	b.warns = append(b.warns, b.label()+": "+problem)
}

type facilityExtraction struct {
	job     *facilityJob
	icao    string
	started time.Time

	def     *facilityDefinition
	request uint32

	// One stream, one definition: the airport record and every child record
	// arrive under the single request above and are terminated by a single END.
	root     *facilityBlock
	children []*facilityBlock
	// Keyed on Type AND payload width, not Type alone. Type is the documented
	// identifier, but it is read from a header offset this file cannot verify from
	// the machine it is written on, and a Type that reads the same for every
	// record would send the whole stream to whichever block the first one
	// resolved to. Two records sharing a Type AND a width are the same block under
	// either reading, so this key is right whether or not the offset is.
	byShape map[shapeKey]*facilityBlock

	done   bool
	failed string
	// Set when records arrived but the airport they describe is not a place: the
	// AIRPORT reference did not decode to a position on Earth, so nothing measured
	// from it means anything. Distinct from `failed`, which is the simulator
	// refusing the request, because the two send the owner to different places.
	unusable string

	// WHAT ARRIVED, as opposed to what was understood. These are counted before
	// any interpretation, and they exist because conflating the two is what made
	// a wrong field width indistinguishable from a missing airport: the aircraft
	// was parked on KUES and the bridge said the simulator did not have it,
	// because anyRecords() counted only records that had been assigned to a block
	// and decoded. Received is now the only thing that decides "not in scenery".
	received   int
	unassigned int // arrived, matched no declared block
	undecoded  int // matched a block, but the length did not fit its layout

	// Every distinct kind of record seen, whether or not it was understood.
	shapes       map[shapeKey]*facilityShape
	shapeOrder   []*facilityShape
	shapesUnseen int // distinct shapes past the cap, counted but not described

	// Warnings about the stream itself rather than about one block's layout.
	noted map[string]bool
	warns []string
}

// How many distinct record shapes are described in full. A correct extraction
// has eight; anything past this many means the stream is not what this file
// thinks it is, and the first few examples already say so.
const facilityShapeLimit = 64

type shapeKey struct {
	simType uint32
	payload int
}

// facilityShape is one distinct kind of record the simulator actually sent: a
// (Type, payload length) pair, how many arrived, and what the first one looked
// like on the wire.
//
// This is recorded for EVERY record before any of it is interpreted — including
// the records that match no declared block, which are precisely the ones worth
// seeing and precisely the ones the failure path used to discard. It is what
// turns the field widths in this file from a guess into a fact: run
// `-airport ICAO` once, read the table, correct the layout.
type facilityShape struct {
	simType  uint32
	payload  int
	parent   uint32
	listSize uint32
	count    int
	readAs   string // the block it was decoded as, or "" if nothing claimed it
	decoded  int    // how many of them decodeRecord actually accepted
	firstHex string
}

// observe records one arriving record and returns its shape, or nil once the
// cap is reached. It never interprets: the point is to hold the evidence even
// when — especially when — nothing below can make sense of it.
func (e *facilityExtraction) observe(payloadBase unsafe.Pointer, parent, simType, listSize uint32, payload int) *facilityShape {
	e.received++
	k := shapeKey{simType: simType, payload: payload}
	s, ok := e.shapes[k]
	if !ok {
		if len(e.shapeOrder) >= facilityShapeLimit {
			e.shapesUnseen++
			return nil
		}
		s = &facilityShape{
			simType: simType, payload: payload, parent: parent, listSize: listSize,
			firstHex: hexPrefix(payloadBase, payload),
		}
		e.shapes[k] = s
		e.shapeOrder = append(e.shapeOrder, s)
	}
	s.count++
	return s
}

// assigned is how many records were matched to a block AND decoded. The gap
// between this and received is the whole diagnosis when an extraction fails.
func (e *facilityExtraction) assigned() int {
	n := 0
	for _, b := range e.allBlocks() {
		n += len(b.records)
	}
	return n
}

// hexPrefix is the head of a record, for reading a layout off the wire. Bounded:
// the first few fields are where a width goes wrong, and a full taxi network of
// hex dumps would bury them.
func hexPrefix(base unsafe.Pointer, payload int) string {
	n := payload
	if n > 48 {
		n = 48
	}
	if n <= 0 {
		return ""
	}
	b := make([]byte, n)
	copy(b, unsafe.Slice((*byte)(base), n))
	return hex.EncodeToString(b)
}

// collectedWarnings is every complaint raised during the extraction, in the
// order they were raised. Used when the document could not be built at all and
// there is therefore nothing else carrying them.
func (e *facilityExtraction) collectedWarnings() []string {
	out := append([]string{}, e.warns...)
	for _, b := range e.allBlocks() {
		out = append(out, b.warns...)
	}
	return out
}

func (e *facilityExtraction) note(problem string) {
	if e.noted[problem] {
		return
	}
	e.noted[problem] = true
	e.warns = append(e.warns, "AIRPORT: "+problem)
}

// allBlocks is the root followed by the children in definition order, which is
// the order everything downstream reports them in.
func (e *facilityExtraction) allBlocks() []*facilityBlock {
	return append([]*facilityBlock{e.root}, e.children...)
}

func (e *facilityExtraction) block(name string) *facilityBlock {
	if name == "" {
		return e.root
	}
	for _, b := range e.children {
		if b.block == name {
			return b
		}
	}
	return nil
}

// declared returns what the AIRPORT record said the count of some child block
// is, or -1 if that record has not arrived or the field was refused. The airport
// is the parent of every child, so it always arrives first.
func (e *facilityExtraction) declared(field string) int {
	if field == "" || len(e.root.records) == 0 {
		return -1
	}
	v := e.root.records[0].num(e.root.index, field)
	if math.IsNaN(v) {
		return -1
	}
	return int(v)
}

func (f *facilityService) begin(sc *simConnect, job *facilityJob) {
	d := sc.facDef
	f.requestSeq++
	ex := &facilityExtraction{
		job:     job,
		icao:    job.icao,
		started: time.Now(),
		def:     d,
		request: uint32(facilityRequestBase) + f.requestSeq,
		root: &facilityBlock{
			fields: d.root, index: d.rootIndex, noted: map[string]bool{},
		},
		byShape: map[shapeKey]*facilityBlock{},
		noted:   map[string]bool{},
		shapes:  map[shapeKey]*facilityShape{},
	}
	for _, c := range d.children {
		ex.children = append(ex.children, &facilityBlock{
			block: c.block, fields: c.fields, index: c.index,
			countField: c.countField, noted: map[string]bool{},
		})
	}
	// ONE request for the whole airport. The parent and every child come back on
	// this one ID, terminated by one END.
	if err := sc.requestFacility(d.id, ex.request, job.icao); err != nil {
		ex.done, ex.failed = true, err.Error()
	}
	f.active = ex
	fmt.Printf("  airport %s: asking the simulator\n", job.icao)
}

// failRequest marks the extraction behind a request ID as failed, from the
// exception handler. Returns the ident, or "" if the request is not ours.
//
// There is nothing left to isolate here: with one definition and one request, a
// refusal means no airport at all, and the caller says so rather than implying
// some of it survived.
func (f *facilityService) failRequest(request uint32, why string) string {
	ex := f.active
	if ex == nil || ex.request != request {
		return ""
	}
	if !ex.done {
		ex.done, ex.failed = true, why
	}
	return ex.icao
}

// consume takes one dispatched message that is not own-aircraft data, traffic,
// an exception, an open or a quit, and decides whether it is facility data.
//
// The test is structural rather than a hard-coded SIMCONNECT_RECV_ID, because
// that enum's numeric values differ across SDK versions and cannot be checked
// from here. Both facility messages carry a request ID as their first field
// after the common header, and this bridge's facility request IDs start at 301
// and are never reused — so a message whose word at offset 12 matches the
// outstanding facility request is facility data and nothing else can be. The
// END marker is the only one that is exactly 16 bytes long.
func (f *facilityService) consume(base unsafe.Pointer, recvID, size uint32) {
	ex := f.active
	if ex == nil || size < facilityEndSize {
		return
	}
	if *(*uint32)(unsafe.Add(base, 12)) != ex.request {
		return
	}

	if size == facilityEndSize {
		if f.recvEnd != recvID {
			f.recvEnd = recvID
			fmt.Printf("  facility END messages arrive as SIMCONNECT_RECV_ID %d\n", recvID)
		}
		// One definition, one request, one END: the airport is finished here.
		ex.done = true
		return
	}
	if size < facilityDataHead {
		return
	}
	if f.recvData != recvID {
		f.recvData = recvID
		fmt.Printf("  facility DATA messages arrive as SIMCONNECT_RECV_ID %d\n", recvID)
	}
	if ex.done {
		return // a straggler after END; never appended, so a record cannot arrive twice
	}

	// SIMCONNECT_RECV_FACILITY_DATA, after the 12-byte common header:
	// UserRequestId(12), UniqueRequestId(16), ParentUniqueRequestId(20),
	// Type(24), IsListItem(28), ItemIndex(32), ListSize(36).
	//
	// ParentUniqueRequestId is 0 only for the root of the tree, which is the
	// AIRPORT node — so that one word separates the airport's own record from
	// every child record, with no enum involved.
	parent := *(*uint32)(unsafe.Add(base, 20))
	simType := *(*uint32)(unsafe.Add(base, 24))
	// ItemIndex is this record's own position within its list. It is what makes
	// the TAXI_NAME → TAXI_PATH join checkable instead of assumed: arrival order
	// only equals the NAME_INDEX space if the simulator emits the conventional
	// empty index-0 sentinel, and nothing here can verify that it does.
	itemIndex := *(*uint32)(unsafe.Add(base, 32))
	listSize := *(*uint32)(unsafe.Add(base, 36))
	payload := int(size) - facilityDataHead

	// Counted and described BEFORE anything tries to understand it. Everything
	// below can fail; this cannot, and it is what the next run is diagnosed from.
	shape := ex.observe(unsafe.Add(base, facilityDataHead), parent, simType, listSize, payload)

	// Identifying the AIRPORT record matters more than identifying any child: it
	// carries the reference position every taxi point and every stand is measured
	// from, and the counts every other block is checked against. Losing it loses
	// the whole airport, so there are three tiers, most-documented first, and each
	// fallback says out loud that it was used.
	blk := ex.root
	switch {
	case parent == 0 && ex.rootByParent(payload):
		blk.simType, blk.simTypeSet = simType, true

	case ex.rootByWidth(payload):
		ex.note("the AIRPORT record arrived with a non-zero ParentUniqueRequestId " +
			"and was identified by its width instead")
		blk.simType, blk.simTypeSet = simType, true

	case ex.rootByPosition(payload):
		ex.note("the AIRPORT record arrived with a non-zero ParentUniqueRequestId AND a width " +
			"this build did not expect; it was identified as the first record of the stream. " +
			"Check airportFields() against the observed layout before trusting the reference " +
			"position — every coordinate in the document depends on it")
		blk.simType, blk.simTypeSet = simType, true

	default:
		if parent == 0 {
			ex.note("ParentUniqueRequestId read zero for more than one record, so offset 20 " +
				"is not the parent link this build assumed. The AIRPORT record is the first " +
				"one that fits its layout; everything after it is identified by width and " +
				"Type instead (add ?raw=1 for the header as it actually arrived)")
		}
		if blk = ex.assign(simType, payload, listSize); blk == nil {
			ex.unassigned++
			return
		}
	}
	if shape != nil {
		shape.readAs = blk.label()
	}

	rec, problem, ok := decodeRecord(unsafe.Add(base, facilityDataHead), payload, blk.fields)
	if problem != "" {
		blk.note(problem)
	}
	if !ok {
		ex.undecoded++
		return
	}
	if shape != nil {
		shape.decoded++
	}
	rec.item = itemIndex
	blk.records = append(blk.records, rec)
}

// ---------------------------------------------------------------------------
// Diagnostics
//
// What the simulator sent, beside what this file expected. Produced on EVERY
// outcome, served with `?raw=1` and printed to the console whenever an
// extraction fails — a failure is exactly when the evidence is needed and
// exactly when there is no document left to carry it.
// ---------------------------------------------------------------------------

type shapeDoc struct {
	SimConnectType uint32 `json:"simconnectType"`
	PayloadBytes   int    `json:"payloadBytes"`
	ParentRequest  uint32 `json:"parentUniqueRequestId"`
	ListSize       uint32 `json:"listSize"`
	Count          int    `json:"count"`
	ReadAs         string `json:"readAs,omitempty"`
	Decoded        int    `json:"decoded"`
	// Declared blocks whose layout is exactly this wide. Empty is the finding:
	// the simulator sent a width this file has no block for.
	FitsBlocks    []string `json:"fitsBlocks"`
	FirstBytesHex string   `json:"firstBytesHex,omitempty"`
}

type layoutDoc struct {
	Block  string   `json:"block"`
	Bytes  int      `json:"bytes"`
	Fields []string `json:"fields"`
}

type facilityDiag struct {
	Note       string `json:"note"`
	Received   int    `json:"recordsReceived"`
	Assigned   int    `json:"recordsAssigned"`
	Unassigned int    `json:"recordsUnassigned"`
	Undecoded  int    `json:"recordsUndecoded"`
	EndSeen    bool   `json:"endSeen"`

	Shapes []shapeDoc  `json:"shapesObserved"`
	Layout []layoutDoc `json:"layoutExpected"`

	Warnings []string `json:"warnings"`
}

func layoutWidth(fs []*facField) int {
	w := 0
	for _, f := range liveFields(fs) {
		w += f.size
	}
	return w
}

// diagnostics puts what arrived next to what this file expected, and tries once
// more to name the blocks that nothing claimed.
func (e *facilityExtraction) diagnostics() *facilityDiag {
	d := &facilityDiag{
		Note: "What the simulator actually sent, beside the layout this bridge expected. " +
			"A shape with no readAs is a record no declared block matched: compare its " +
			"payloadBytes against layoutExpected and correct the field table.",
		Received:   e.received,
		Assigned:   e.assigned(),
		Unassigned: e.unassigned,
		Undecoded:  e.undecoded,
		EndSeen:    e.done && e.failed == "",
		Shapes:     []shapeDoc{},
		Layout:     []layoutDoc{},
		Warnings:   append([]string{}, e.collectedWarnings()...),
	}

	for _, b := range e.allBlocks() {
		fields := make([]string, 0, len(b.fields))
		for _, f := range b.fields {
			name := fmt.Sprintf("%s:%d", f.name, f.size)
			if f.rejected {
				name += "(REJECTED)"
			}
			fields = append(fields, name)
		}
		d.Layout = append(d.Layout, layoutDoc{
			Block: b.label(), Bytes: layoutWidth(b.fields), Fields: fields,
		})
	}

	for _, s := range e.shapeOrder {
		var fits []string
		for _, b := range e.allBlocks() {
			if layoutWidth(b.fields) == s.payload {
				fits = append(fits, b.label())
			}
		}
		if fits == nil {
			fits = []string{}
		}
		d.Shapes = append(d.Shapes, shapeDoc{
			SimConnectType: s.simType, PayloadBytes: s.payload,
			ParentRequest: s.parent, ListSize: s.listSize,
			Count: s.count, ReadAs: s.readAs, Decoded: s.decoded,
			FitsBlocks: fits, FirstBytesHex: s.firstHex,
		})
	}
	if e.shapesUnseen > 0 {
		d.Warnings = append(d.Warnings, fmt.Sprintf(
			"%d further distinct record shapes were not described (cap is %d)",
			e.shapesUnseen, facilityShapeLimit))
	}
	d.Warnings = append(d.Warnings, e.nameByCount()...)
	return d
}

// nameByCount identifies an unclaimed record shape by how many of them arrived.
//
// This is the check that does not depend on the widths in this file being right,
// which is what makes it worth having: the AIRPORT record declares N_RUNWAYS,
// N_TAXI_POINTS and the rest, so a group of records nothing matched can still be
// named by counting it. The result is the actionable sentence — "TAXI_POINT
// declares 246, 246 records of 20 bytes arrived, this build expects 16" —
// rather than a shrug about a missing airport.
//
// It only ever produces a warning. Nothing is decoded on this basis: a record
// read against the wrong width yields coordinates that look plausible and are
// not, which is the outcome this whole file is arranged to avoid.
func (e *facilityExtraction) nameByCount() []string {
	var out []string
	for _, s := range e.shapeOrder {
		if s.readAs != "" || s.parent == 0 {
			continue
		}
		var match *facilityBlock
		hits := 0
		for _, b := range e.children {
			if n := e.declared(b.countField); n > 0 && n == s.count {
				match, hits = b, hits+1
			}
		}
		if hits != 1 {
			continue
		}
		out = append(out, fmt.Sprintf(
			"SIMCONNECT_FACILITY_DATA_TYPE %d sent %d records of %d bytes and nothing claimed them; "+
				"the airport declares %d %s, so that is what they are — this build expects %s to be "+
				"%d bytes, and the field table for it is wrong",
			s.simType, s.count, s.payload,
			e.declared(match.countField), match.label(),
			match.label(), layoutWidth(match.fields)))
	}
	// The AIRPORT record itself, which cannot be named by count because it is the
	// thing that carries the counts. Its width is the one to check first: without
	// it there is no reference point and therefore no document at all.
	//
	// The candidate is the record whose ParentUniqueRequestId is 0, and failing
	// that the first record of the stream — a node's children cannot precede it,
	// so if the airport arrived at all it arrived first.
	if len(e.root.records) == 0 && len(e.shapeOrder) > 0 {
		candidate := e.shapeOrder[0]
		for _, s := range e.shapeOrder {
			if s.parent == 0 {
				candidate = s
				break
			}
		}
		out = append(out, fmt.Sprintf(
			"the AIRPORT record never decoded. The first record of the stream was %d bytes "+
				"(SIMCONNECT_FACILITY_DATA_TYPE %d, parent %d) and this build expects %d — correct "+
				"airportFields() first, because every coordinate is measured from it",
			candidate.payload, candidate.simType, candidate.parent, layoutWidth(e.root.fields)))
	}
	return out
}

// printShapes puts the same table on the console, which is where -airport is
// read from and the only place a 404 or a 502 can carry evidence.
func (e *facilityExtraction) printShapes(d *facilityDiag) {
	fmt.Printf("    %d records received, %d assigned, %d unassigned, %d undecoded\n",
		d.Received, d.Assigned, d.Unassigned, d.Undecoded)
	if len(d.Shapes) > 0 {
		fmt.Printf("    %-6s %-8s %-8s %-8s %-16s %s\n",
			"type", "bytes", "count", "listSize", "read as", "widths that fit")
		for _, s := range d.Shapes {
			readAs := s.ReadAs
			if readAs == "" {
				readAs = "— nothing —"
			}
			fmt.Printf("    %-6d %-8d %-8d %-8d %-16s %s\n",
				s.SimConnectType, s.PayloadBytes, s.Count, s.ListSize,
				readAs, strings.Join(s.FitsBlocks, ","))
		}
	}
	fmt.Println("    this bridge expects:")
	for _, l := range d.Layout {
		fmt.Printf("      %-20s %d bytes\n", l.Block, l.Bytes)
	}
	for _, w := range d.Warnings {
		fmt.Printf("    %s\n", w)
	}
	fmt.Println("    Full detail, including the first bytes of each record: " +
		"curl 'http://localhost:49005/airport/" + e.icao + "?refresh=1&raw=1&pretty=1'")
}

// countMatches reports whether a record's ListSize is the count the AIRPORT
// block declared for this block. `declared` returns -1 when the AIRPORT record
// has not arrived or the count field was refused, and -1 never equals a
// uint32, so a missing count answers "no evidence" rather than "match".
func (e *facilityExtraction) countMatches(b *facilityBlock, listSize uint32) bool {
	return listSize != 0 && e.declared(b.countField) == int(listSize)
}

// rootByWidth claims the airport record when its width is unmistakable: exactly
// the declared root layout, and no child block is that wide.
// rootByParent is the documented identification — ParentUniqueRequestId is zero
// only for the tree's root — and it is GUARDED, because the offset it is read
// from cannot be verified from the machine this file is written on, and a wrong
// offset reads zero for every record.
//
// Unguarded, that handed the entire stream to the AIRPORT block. KUES showed it
// exactly: the airport itself decoded perfectly — name, position, elevation,
// and every declared count — while five distinct child widths (80, 72, 16, 28
// and 32 bytes) were all measured against the airport's own 160-byte layout and
// skipped, so the document came back with 2 runways and 7 frequencies declared
// and none delivered.
//
// The root is ONE record. A second record claiming to be it is evidence about
// the offset, not about the record, so the claim is allowed once and only for a
// width the airport layout can actually accept.
func (e *facilityExtraction) rootByParent(payload int) bool {
	return len(e.root.records) == 0 && layoutFit(e.root.fields, payload) > 0
}

func (e *facilityExtraction) rootByWidth(payload int) bool {
	return len(e.root.records) == 0 && layoutFit(e.root.fields, payload) == 2 &&
		!e.childFitsExactly(payload)
}

// rootByPosition is the last resort, and rests on the one thing about the stream
// that cannot be otherwise: a node's children cannot precede it, so the FIRST
// record of the tree is the AIRPORT. It fires only for that first record and
// only while no root has been claimed, so it can never take a record a child
// block was going to get.
//
// Without this tier, an airport whose root arrives with an unexpected parent AND
// an unexpected width is indistinguishable from an airport that is not in the
// scenery at all — which is the shape of the KUES report: records arriving, an
// aircraft parked on the field, and "the simulator does not have it".
func (e *facilityExtraction) rootByPosition(payload int) bool {
	return len(e.root.records) == 0 && e.received == 1 && layoutFit(e.root.fields, payload) > 0
}

// childFitsExactly reports whether any unclaimed child block has exactly this
// record width, which is the test that keeps the root fallback above from
// stealing a child's records.
func (e *facilityExtraction) childFitsExactly(payload int) bool {
	for _, b := range e.children {
		if !b.simTypeSet && layoutFit(b.fields, payload) == 2 {
			return true
		}
	}
	return false
}

// assign decides which child block a record belongs to.
//
// With one definition there is no longer a request ID per block, so the record
// has to identify itself, and the only header field that could is
// SIMCONNECT_FACILITY_DATA_TYPE — an enum whose numeric values differ across SDK
// versions and cannot be checked from this machine. So the value is used ONLY AS
// AN OPAQUE GROUP KEY: two records sharing a Type are the same block, whatever
// that number means. Which block it is comes from evidence that can be checked:
//
//  1. the record's own length must fit the block's live layout, exactly if
//     possible and otherwise only by a trailing string of a different width —
//     and that second case is admitted ONLY with the count evidence below,
//     because a lone trailing string fits any length at all;
//  2. ListSize should equal the count the AIRPORT record declared for that
//     block, which is what separates TAXI_PARKING from TAXI_PATH — both are 28
//     bytes wide;
//  3. failing a unique answer, definition order, since the SDK returns the tree
//     in the order the definition declared it.
//
// A block is claimed by at most one Type, so a wrong guess cannot go on to
// swallow the block it was confused with, and build()'s comparison against the
// declared counts marks the document incomplete if any of this went wrong.
func (e *facilityExtraction) assign(simType uint32, payload int, listSize uint32) *facilityBlock {
	key := shapeKey{simType: simType, payload: payload}
	if b, ok := e.byShape[key]; ok {
		return b
	}

	best := 0
	var fits []*facilityBlock
	var absorbers []string
	for _, b := range e.children {
		if b.simTypeSet {
			continue // already claimed by another Type
		}
		q := layoutFit(b.fields, payload)
		// Grade 1 — "the length is explained by the trailing string being a
		// different width than declared" — is a WILDCARD for a block whose fixed
		// part is small: TAXI_NAME's is zero, so it matches any length at all, and
		// FREQUENCY's is eight. Left ungated, a block whose declared width is
		// wrong is not dropped, it is absorbed. HELIPAD is the live exposure: at
		// 44 bytes it is the only child whose width is not a multiple of eight, so
		// it is the one that breaks if records carry trailing struct padding — and
		// its records would then land in TAXI_NAME and shift every taxiway
		// designator. So a grade-1 fit has to bring independent evidence: the
		// record's own ListSize must be the count the AIRPORT block declared for
		// that block.
		if q == 1 && !e.countMatches(b, listSize) {
			absorbers = append(absorbers, b.label())
			continue
		}
		switch {
		case q > best:
			best, fits = q, []*facilityBlock{b}
		case q == best && q > 0:
			fits = append(fits, b)
		}
	}
	if len(fits) == 0 {
		// Nothing UNCLAIMED fits. A block already claimed by another shape can still
		// be the right answer two ways: a trailing string makes one block's records
		// vary in width, and a Type that reads the same for every record makes every
		// shape look new. Only an EXACT fit is allowed to reuse a claimed block —
		// grade 1 is a wildcard, and admitting it here would let one block absorb
		// the whole stream, which is the failure this whole function exists to stop.
		for _, b := range e.children {
			if b.simTypeSet && layoutFit(b.fields, payload) == 2 {
				e.byShape[key] = b
				return b
			}
		}
		if len(absorbers) > 0 {
			e.note(fmt.Sprintf("a %d-byte child record (SIMCONNECT_FACILITY_DATA_TYPE %d, "+
				"ListSize %d) fits no unclaimed block exactly. %s could only have taken it by "+
				"reading its trailing string at a different width, and the declared counts do "+
				"not support that, so it was DROPPED rather than absorbed — a field name or "+
				"width in the table is wrong",
				payload, simType, listSize, strings.Join(absorbers, " and ")))
			return nil
		}
		e.note(fmt.Sprintf("a %d-byte child record (SIMCONNECT_FACILITY_DATA_TYPE %d) fits no "+
			"unclaimed block and was dropped — a field name or width in the table is wrong",
			payload, simType))
		return nil
	}

	choice := fits[0] // definition order
	if len(fits) > 1 {
		var byCount *facilityBlock
		hits := 0
		for _, b := range fits {
			if e.countMatches(b, listSize) {
				byCount, hits = b, hits+1
			}
		}
		switch {
		case hits == 1:
			choice = byCount
		default:
			// Neither width nor count decided it. Definition order is the tie-break,
			// and it is said out loud rather than assumed silently.
			names := make([]string, 0, len(fits))
			for _, b := range fits {
				names = append(names, b.label())
			}
			e.note(fmt.Sprintf("%s have the same record width and the declared counts did not "+
				"separate them; SIMCONNECT_FACILITY_DATA_TYPE %d was read as %s, in definition "+
				"order — check the counts before trusting it",
				strings.Join(names, " and "), simType, choice.label()))
		}
	}
	choice.simType, choice.simTypeSet = simType, true
	e.byShape[key] = choice
	return choice
}

// decodeRecord unpacks one record against a field layout.
//
// The length check is the load-bearing part. Field names and widths here are
// read off the SDK documentation and cannot be verified from this machine, so
// the record's own size is the only independent evidence that the layout is
// right. A mismatch that can be explained by the trailing string being a
// different width than declared is repaired — that is the single most likely
// error and the only one that is safe to absorb, because every fixed-width field
// sits ahead of it. Anything else is refused with a named warning, because
// decoding a shifted record produces coordinates that look plausible and are
// wrong, which is the worst outcome available.
func decodeRecord(base unsafe.Pointer, payload int, fs []*facField) (facRecord, string, bool) {
	live := liveFields(fs)
	sizes := make([]int, len(live))
	want := 0
	for i, f := range live {
		sizes[i] = f.size
		want += f.size
	}

	problem := ""
	if payload != want {
		last := len(live) - 1
		fixed := want
		if last >= 0 {
			fixed = want - sizes[last]
		}
		if last >= 0 && live[last].kind == fStr && payload > fixed {
			problem = fmt.Sprintf("record is %d bytes, layout expects %d — "+
				"trailing string %s read as %d bytes instead of %d",
				payload, want, live[last].name, payload-fixed, sizes[last])
			sizes[last] = payload - fixed
		} else {
			return facRecord{}, fmt.Sprintf("record is %d bytes, layout expects %d — "+
				"block skipped; a field name or width in the table is wrong", payload, want), false
		}
	}

	rec := facRecord{n: make([]float64, len(fs)), s: make([]string, len(fs))}
	off, li := 0, 0
	for i, f := range fs {
		if f.rejected {
			rec.n[i] = math.NaN()
			continue
		}
		size := sizes[li]
		li++
		switch f.kind {
		case fF64:
			rec.n[i] = *(*float64)(unsafe.Add(base, off))
		case fF32:
			rec.n[i] = float64(*(*float32)(unsafe.Add(base, off)))
		case fI32:
			rec.n[i] = float64(*(*int32)(unsafe.Add(base, off)))
		case fStr:
			rec.n[i] = math.NaN()
			rec.s[i] = cstring(base, off, size)
		}
		off += size
	}
	return rec, problem, true
}

// liveFields drops the fields SimConnect refused to define. It does not send a
// field it rejected, so those are absent from the wire as well as from the
// decode, and every length computed here has to agree with that.
func liveFields(fs []*facField) []*facField {
	live := make([]*facField, 0, len(fs))
	for _, f := range fs {
		if !f.rejected {
			live = append(live, f)
		}
	}
	return live
}

// layoutFit scores a record length against a field layout: 2 for an exact
// match, 1 for one explainable by the trailing string having a different width
// than declared, 0 for no. Same rule decodeRecord applies, so a record assign()
// hands to a block is one decodeRecord will accept.
//
// The two grades matter: TAXI_NAME is a lone string and fits any length at all,
// so it would otherwise claim the first block whose declared width was wrong.
// Ranking exact matches first is half the answer; the other half is in assign,
// which will not take a grade 1 without the declared count agreeing — the grade
// alone is a wildcard and cannot be trusted to drop anything.
func layoutFit(fs []*facField, payload int) int {
	live := liveFields(fs)
	if len(live) == 0 || payload <= 0 {
		return 0
	}
	want := 0
	for _, f := range live {
		want += f.size
	}
	if payload == want {
		return 2
	}
	if last := live[len(live)-1]; last.kind == fStr && payload > want-last.size {
		return 1
	}
	return 0
}

func cstring(base unsafe.Pointer, off, size int) string {
	if size <= 0 {
		return ""
	}
	b := make([]byte, size)
	copy(b, unsafe.Slice((*byte)(unsafe.Add(base, off)), size))
	if i := bytes.IndexByte(b, 0); i >= 0 {
		b = b[:i]
	}
	return strings.TrimSpace(string(b))
}

func (f *facilityService) finish(timedOut bool) {
	ex := f.active
	f.active = nil
	if ex == nil {
		return
	}
	reply := func(res facilityResult) {
		select {
		case ex.job.reply <- res:
		default:
		}
	}

	// Every failure carries the same evidence, on the console and in the reply.
	// A failed extraction is exactly when it is needed and exactly when there is
	// no document left to carry it — which is how a wrong field width came to
	// print as "the simulator does not have it" for an airport the aircraft was
	// parked on.
	diag := ex.diagnostics()
	fail := func(status int, console string, err error) {
		fmt.Printf("  airport %s: %s\n", ex.icao, console)
		ex.printShapes(diag)
		reply(facilityResult{status: status, err: err, diag: diag})
	}

	// The request itself was refused — not a missing airport. Saying "not found"
	// would send the owner looking at the scenery instead of at the message the
	// simulator actually sent.
	if ex.failed != "" {
		fail(http.StatusServiceUnavailable,
			"the AIRPORT request failed — "+ex.failed,
			fmt.Errorf("the simulator refused the airport request: %s", ex.failed))
		return
	}

	// NOTHING ARRIVED. This is the only state that means the scenery does not
	// have the ident, and it is now decided by what was RECEIVED rather than by
	// what was successfully decoded. Those are different questions, and answering
	// the second while asking the first is the bug this replaces.
	if ex.received == 0 {
		f.recordMiss(ex.icao)
		fail(http.StatusNotFound, "the simulator does not have it — nothing arrived at all",
			errors.New("airport not found in loaded scenery"))
		return
	}

	// Records arrived but the AIRPORT record was not among the ones this file
	// could read. Every coordinate in the document is measured from the reference
	// it carries, so there is nothing to build — but this is a fault in the field
	// table HERE, not in the scenery, and it must never be reported as a 404 or
	// cached as a miss.
	if len(ex.root.records) == 0 {
		fail(http.StatusBadGateway, fmt.Sprintf(
			"%d records arrived but the AIRPORT record did not decode — the field layout in "+
				"this bridge is wrong, not the scenery", ex.received),
			fmt.Errorf("the simulator sent %d records but none decoded as the airport; "+
				"the bridge's field layout is wrong (add ?raw=1 for what arrived)", ex.received))
		return
	}

	if timedOut {
		// Something came back but not all of it: the extraction really did stall,
		// and a half-delivered taxi network must never be served — it renders as a
		// complete diagram of an airport that does not exist.
		fail(http.StatusGatewayTimeout, "extraction timed out — not serving a partial airport",
			errors.New("extraction timed out before the simulator finished"))
		return
	}

	doc, raw := ex.build()
	if doc == nil {
		// Records arrived and decoded into something that is not an airport. This
		// is a layout fault in this file, not a fault of the scenery or of the
		// simulator, so it says exactly that.
		why := ex.unusable
		if why == "" {
			why = "the airport record decoded but produced no document"
		}
		fail(http.StatusServiceUnavailable, why,
			fmt.Errorf("the airport did not decode to a usable position: %s", why))
		return
	}
	if raw != nil {
		raw.Observed = diag
	}
	entry := &cachedAirport{doc: doc, raw: raw}
	// Published to memory here — a map insert under a mutex, microseconds — and
	// written to disk on a goroutine. Marshalling a large taxi network to indented
	// JSON and writing several megabytes is tens to hundreds of milliseconds, and
	// this is the thread that has to keep draining the dispatch queue: doing it
	// inline stalls telemetry in one lump at the end of every extraction, which is
	// the same failure as the sleep-per-record it took to get here. The document
	// is immutable once built, so nothing is shared but the pointer.
	f.publish(entry)
	f.writes.Add(1)
	go func() {
		defer f.writes.Done()
		f.persist(entry)
	}()
	incomplete := ""
	if !doc.Complete {
		incomplete = "  (INCOMPLETE — read the warnings before drawing it)"
	}
	fmt.Printf("  airport %s: %s, %d runways, %d frequencies, %d taxi paths, %d parking%s\n",
		doc.ICAO, doc.Airport.Name, len(doc.Runways), len(doc.Frequencies),
		doc.Airport.Counts.TaxiPaths, doc.Airport.Counts.TaxiParkings, incomplete)
	reply(facilityResult{entry: entry, status: http.StatusOK})
}

// ---------------------------------------------------------------------------
// The document
//
// Units and conventions, decided once and stated here because half of them are
// conversions and every conversion is somewhere to make a silent mistake:
//
//   - Feet, degrees and degrees TRUE throughout. magVarDeg is carried at the
//     airport level and the magnetic conversion is done in the app, matching how
//     XATT's true heading is already handled.
//   - The `points` array is LAT FIRST. That is deliberately the opposite of
//     XGPS, which is longitude-first only because ForeFlight's spec says so.
//     Every geographic type this feeds — MapFeatures.Airport(latitude:longitude:),
//     AirspaceShape.ring — is lat-first, and matching the consumer beats matching
//     an unrelated wire format. Every other coordinate uses named "lat"/"lon"
//     keys, so `points` is the single place the order is implicit.
//   - Every coded field carries the integer SimConnect returned AND this file's
//     name for it: "surface": 0, "surfaceName": "CONCRETE". The enum tables here
//     cannot be verified from this machine, so a mis-mapped value has to be
//     correctable from the iPad side without a new bridge build, and a value
//     never seen before degrades to a number rather than to a confident wrong
//     label.
// ---------------------------------------------------------------------------

type facilityDoc struct {
	Schema      int    `json:"schema"`
	ICAO        string `json:"icao"`
	Source      string `json:"source"`
	Bridge      string `json:"bridge"`
	ExtractedAt string `json:"extractedAt"`

	// False when the records that arrived do not match the counts the AIRPORT
	// block declared. The document is still served — the counts are themselves
	// unverified — but nothing should draw a diagram from it without saying so.
	Complete bool `json:"complete"`

	Airport     airportDoc   `json:"airport"`
	Frequencies []freqDoc    `json:"frequencies"`
	Runways     []runwayDoc  `json:"runways"`
	Helipads    []helipadDoc `json:"helipads"`
	Taxi        *taxiDoc     `json:"taxi,omitempty"`
	Warnings    []string     `json:"warnings"`
	Raw         *rawBlocks   `json:"raw,omitempty"`
}

type latLon struct {
	Lat float64 `json:"lat"`
	Lon float64 `json:"lon"`
}

type towerDoc struct {
	Lat         float64 `json:"lat"`
	Lon         float64 `json:"lon"`
	ElevationFt float64 `json:"elevationFt"`
}

type countsDoc struct {
	Runways      int `json:"runways"`
	Frequencies  int `json:"frequencies"`
	Helipads     int `json:"helipads"`
	TaxiPoints   int `json:"taxiPoints"`
	TaxiPaths    int `json:"taxiPaths"`
	TaxiNames    int `json:"taxiNames"`
	TaxiParkings int `json:"taxiParkings"`
}

type airportDoc struct {
	Name        string  `json:"name"`
	Lat         float64 `json:"lat"`
	Lon         float64 `json:"lon"`
	ElevationFt float64 `json:"elevationFt"`
	MagVarDeg   float64 `json:"magVarDeg"`
	Region      string  `json:"region"`

	Tower                *towerDoc `json:"tower,omitempty"`
	TransitionAltitudeFt *float64  `json:"transitionAltitudeFt"`

	// What arrived, and what the AIRPORT block said should arrive.
	Counts   countsDoc  `json:"counts"`
	Declared *countsDoc `json:"declared,omitempty"`
}

type freqDoc struct {
	Type     int     `json:"type"`
	TypeName string  `json:"typeName"`
	Name     string  `json:"name"`
	MHz      float64 `json:"mhz"`
}

type runwayEndDoc struct {
	Ident       string  `json:"ident"`
	Number      int     `json:"number"`
	Designator  string  `json:"designator"`
	HeadingTrue float64 `json:"headingTrue"`
	// Physical end of pavement. The RUNWAY block carries no displaced-threshold
	// field, so this is where the concrete starts, NOT where the numbers are
	// painted. At a field with significant displacement the two differ.
	Threshold latLon `json:"threshold"`
	End       latLon `json:"end"`
	ILSIcao   string `json:"ilsIcao,omitempty"`
}

type runwayDoc struct {
	Lat               float64      `json:"lat"`
	Lon               float64      `json:"lon"`
	ElevationFt       float64      `json:"elevationFt"`
	HeadingTrue       float64      `json:"headingTrue"`
	LengthFt          float64      `json:"lengthFt"`
	WidthFt           float64      `json:"widthFt"`
	Surface           int          `json:"surface"`
	SurfaceName       string       `json:"surfaceName"`
	PatternAltitudeFt float64      `json:"patternAltitudeFt"`
	SlopeDeg          float64      `json:"slopeDeg"`
	Primary           runwayEndDoc `json:"primary"`
	Secondary         runwayEndDoc `json:"secondary"`
}

type helipadDoc struct {
	Lat         float64 `json:"lat"`
	Lon         float64 `json:"lon"`
	ElevationFt float64 `json:"elevationFt"`
	HeadingTrue float64 `json:"headingTrue"`
	LengthFt    float64 `json:"lengthFt"`
	WidthFt     float64 `json:"widthFt"`
	Surface     int     `json:"surface"`
	SurfaceName string  `json:"surfaceName"`
	Type        int     `json:"type"`
	TypeName    string  `json:"typeName"`
}

type parkingDoc struct {
	Lat         float64 `json:"lat"`
	Lon         float64 `json:"lon"`
	RadiusFt    float64 `json:"radiusFt"`
	HeadingTrue float64 `json:"headingTrue"`
	Type        int     `json:"type"`
	TypeName    string  `json:"typeName"`
	Name        string  `json:"name"`
	Number      int     `json:"number"`
	Ident       string  `json:"ident"`
	// Taxiways that reach this stand, derived from the PARKING-type paths that
	// end at it. Not a field the SDK supplies.
	TaxiNames []string `json:"taxiNames"`
}

type pathDoc struct {
	Type     int    `json:"type"`
	TypeName string `json:"typeName"`
	// Index into taxi.points.
	From int `json:"from"`
	// Index into taxi.points, for every kind of path except PARKING.
	To *int `json:"to,omitempty"`
	// Index into taxi.parkings, for PARKING paths only. The taxi-point count
	// that SimConnect adds to the raw index has already been subtracted — the
	// documented trap is gone at this boundary, and the app's only failure mode
	// is an out-of-range check in one place.
	ToParking *int    `json:"toParking,omitempty"`
	WidthFt   float64 `json:"widthFt"`
	// The resolved designator, or null for an unnamed path. NOT index 0, and not
	// "" — the app is never asked to redo the join.
	Name        *string `json:"name"`
	NameIndex   int     `json:"nameIndex"`
	RunwayIdent string  `json:"runwayIdent,omitempty"`
	Surface     int     `json:"surface"`
	SurfaceName string  `json:"surfaceName"`
}

type taxiDoc struct {
	Names    []string     `json:"names"`
	Points   [][2]float64 `json:"points"` // LAT FIRST — see the note above
	Parkings []parkingDoc `json:"parkings"`
	Paths    []pathDoc    `json:"paths"`
}

type rawBlock struct {
	Block string `json:"block"`
	// The SIMCONNECT_FACILITY_DATA_TYPE the simulator used. Recorded rather than
	// relied upon; this is how the enum stops being a guess.
	SimConnectType uint32   `json:"simconnectType"`
	Fields         []string `json:"fields"`
	Records        [][]any  `json:"records"`
	Failed         string   `json:"failed,omitempty"`
	Warnings       []string `json:"warnings,omitempty"`
}

type rawBlocks struct {
	Note   string     `json:"note"`
	Blocks []rawBlock `json:"blocks"`
	// What arrived on the wire, beside what this file expected. Present even
	// when every block decoded cleanly, because that is the run in which the
	// widths get confirmed rather than merely not disproved.
	Observed *facilityDiag `json:"observed,omitempty"`
}

// ---------------------------------------------------------------------------

const (
	metresToFeet = 3.280839895013123
	wgs84A       = 6378137.0
	wgs84F       = 1 / 298.257223563
)

// metresPerDegree returns the local scale of the tangent plane at a latitude.
//
// This is the one place the BIAS_X / BIAS_Z metres become geography, and it
// happens here rather than in the app for the reason the design gives: it is a
// transform with an axis and a sign convention, i.e. exactly the class of thing
// that already cost this project a debugging session, and it is checkable
// against a known gate on the machine that has the simulator.
func metresPerDegree(latDeg float64) (perLat, perLon float64) {
	e2 := wgs84F * (2 - wgs84F)
	phi := latDeg * math.Pi / 180
	s := math.Sin(phi)
	w := math.Sqrt(1 - e2*s*s)
	rM := wgs84A * (1 - e2) / (w * w * w) // metres per radian of latitude
	rN := wgs84A / w                      // metres per radian of longitude at the equator of the prime vertical
	return rM * math.Pi / 180, rN * math.Cos(phi) * math.Pi / 180
}

func round7(v float64) float64 { return math.Round(v*1e7) / 1e7 }

func (e *facilityExtraction) build() (*facilityDoc, *rawBlocks) {
	if len(e.root.records) == 0 {
		return nil, nil
	}
	ai := e.root.index
	a := e.root.records[0]

	refLat := a.val(ai, "LATITUDE")
	refLon := a.val(ai, "LONGITUDE")

	// The airport reference has to be a position on Earth before anything is
	// measured from it.
	//
	// Every coordinate in this document — every taxi point, every stand, every
	// runway threshold — is the reference plus an offset, so if the reference is
	// wrong the whole airport is wrong in a way that still looks like an airport.
	// And this is the value that goes wrong FIRST when facilityDataHead or a field
	// width is off: those two doubles are simply whatever bytes happen to sit at
	// the front of the payload. Refusing here, by name, is the difference between
	// a diagnosable failure and a 500 from renderFacility with the raw view — the
	// one thing that shows the layout — dead alongside it.
	if !finite(refLat) || !finite(refLon) ||
		math.Abs(refLat) > 90 || math.Abs(refLon) > 180 ||
		(refLat == 0 && refLon == 0) {
		e.unusable = fmt.Sprintf(
			"the AIRPORT record decoded to latitude %g, longitude %g, which is not a "+
				"position on Earth. Either facilityDataHead (%d) or an AIRPORT field width "+
				"is wrong, or SimConnect refused LATITUDE/LONGITUDE by name",
			refLat, refLon, facilityDataHead)
		return nil, nil
	}
	perLat, perLon := metresPerDegree(refLat)

	// East/north metres from the airport reference to latitude and longitude.
	// perLon collapses to zero at the poles; no airport is there, but a divide by
	// zero would produce Inf coordinates rather than an error, so it is guarded.
	nonFinite := 0
	local := func(east, north float64) (float64, float64) {
		if perLon == 0 || perLat == 0 {
			return refLat, refLon
		}
		lat, lon := refLat+north/perLat, refLon+east/perLon
		if !finite(lat) || !finite(lon) {
			// A bias that is not a number is a decode fault, not a position.
			// Collapsed onto the reference and COUNTED: emitting it would make the
			// whole document unmarshalable, and dropping it silently would move a
			// taxiway somewhere plausible.
			nonFinite++
			return refLat, refLon
		}
		return round7(lat), round7(lon)
	}

	doc := &facilityDoc{
		Schema:      facilitySchema,
		ICAO:        e.icao,
		Source:      "MSFS/SimConnect",
		Bridge:      bridgeVersion,
		ExtractedAt: time.Now().UTC().Format(time.RFC3339),
		Frequencies: []freqDoc{},
		Runways:     []runwayDoc{},
		Helipads:    []helipadDoc{},
		Warnings:    []string{},
	}
	warn := func(format string, args ...any) {
		doc.Warnings = append(doc.Warnings, fmt.Sprintf(format, args...))
	}
	if e.failed != "" {
		warn("AIRPORT: %s", e.failed)
	}
	doc.Warnings = append(doc.Warnings, e.warns...)
	for _, b := range e.allBlocks() {
		doc.Warnings = append(doc.Warnings, b.warns...)
	}
	// A field the simulator refused is missing from every record of its block, and
	// the app has to be told rather than left to wonder why a value is zero.
	// Named by block, because LATITUDE appears in three of them and only the one
	// that was refused is affected.
	for _, f := range e.def.root {
		if f.rejected {
			warn("field AIRPORT.%s was rejected by SimConnect and is missing from every record", f.name)
		}
	}
	for _, c := range e.def.children {
		for _, f := range c.fields {
			if f.rejected {
				warn("field %s.%s was rejected by SimConnect and is missing from every record",
					blockLabel(c.block), f.name)
			}
		}
	}

	if ident := a.text(ai, "ICAO"); ident != "" && !strings.EqualFold(ident, e.icao) {
		// Idents repeat worldwide and the request did not pin a region. Saying so
		// is the difference between a wrong diagram and a known-wrong diagram.
		warn("requested %s but the simulator answered with %s", e.icao, ident)
	}

	doc.Airport = airportDoc{
		Name:        a.text(ai, "NAME64"),
		Lat:         round7(refLat),
		Lon:         round7(refLon),
		ElevationFt: a.val(ai, "ALTITUDE") * metresToFeet,
		MagVarDeg:   a.val(ai, "MAGVAR"),
		Region:      a.text(ai, "REGION"),
	}
	if tLat, tLon := a.num(ai, "TOWER_LATITUDE"), a.num(ai, "TOWER_LONGITUDE"); finite(tLat) &&
		finite(tLon) && math.Abs(tLat) <= 90 && math.Abs(tLon) <= 180 &&
		(tLat != 0 || tLon != 0) {
		doc.Airport.Tower = &towerDoc{
			Lat: round7(tLat), Lon: round7(tLon),
			ElevationFt: a.val(ai, "TOWER_ALTITUDE") * metresToFeet,
		}
	}

	// --- Frequencies -------------------------------------------------------
	if b := e.block("FREQUENCY"); b != nil {
		fi := b.index
		for _, r := range b.records {
			t := r.int(fi, "TYPE")
			doc.Frequencies = append(doc.Frequencies, freqDoc{
				Type:     t,
				TypeName: frequencyTypeName(t),
				Name:     r.text(fi, "NAME"),
				// SimConnect answers in whole hertz. The conversion happens here,
				// at the parse boundary, so no display code ever holds Hz.
				MHz: math.Round(r.val(fi, "FREQUENCY")/1e3) / 1e3,
			})
		}
	}

	// --- Runways -----------------------------------------------------------
	if b := e.block("RUNWAY"); b != nil {
		ri := b.index
		radiansLooking := len(b.records) > 1
		for _, r := range b.records {
			lat, lon := r.val(ri, "LATITUDE"), r.val(ri, "LONGITUDE")
			hdg := norm360(r.val(ri, "HEADING"))
			lengthM := r.val(ri, "LENGTH")
			surface := r.int(ri, "SURFACE")
			if math.Abs(r.val(ri, "HEADING")) > 6.3 {
				radiansLooking = false
			}

			// Threshold and departure end, half a runway either side of the centre
			// along the heading. SimConnect's RUNWAY latitude/longitude is the
			// CENTRE — treating it as the approach end puts the whole rectangle
			// half a runway out of place, which at a 12,000 ft field is a mile.
			half := lengthM / 2
			dLat := half * math.Cos(hdg*math.Pi/180) / nonZero(perLat)
			dLon := half * math.Sin(hdg*math.Pi/180) / nonZero(perLon)

			pNum, pDes := r.int(ri, "PRIMARY_NUMBER"), r.int(ri, "PRIMARY_DESIGNATOR")
			sNum, sDes := r.int(ri, "SECONDARY_NUMBER"), r.int(ri, "SECONDARY_DESIGNATOR")

			doc.Runways = append(doc.Runways, runwayDoc{
				Lat: round7(lat), Lon: round7(lon),
				ElevationFt:       r.val(ri, "ALTITUDE") * metresToFeet,
				HeadingTrue:       hdg,
				LengthFt:          lengthM * metresToFeet,
				WidthFt:           r.val(ri, "WIDTH") * metresToFeet,
				Surface:           surface,
				SurfaceName:       surfaceName(surface),
				PatternAltitudeFt: r.val(ri, "PATTERN_ALTITUDE") * metresToFeet,
				SlopeDeg:          r.val(ri, "SLOPE"),
				Primary: runwayEndDoc{
					Ident: runwayIdent(pNum, pDes), Number: pNum,
					Designator:  designatorName(pDes),
					HeadingTrue: hdg,
					Threshold:   latLon{round7(lat - dLat), round7(lon - dLon)},
					End:         latLon{round7(lat + dLat), round7(lon + dLon)},
					ILSIcao:     r.text(ri, "PRIMARY_ILS_ICAO"),
				},
				Secondary: runwayEndDoc{
					Ident: runwayIdent(sNum, sDes), Number: sNum,
					Designator:  designatorName(sDes),
					HeadingTrue: norm360(hdg + 180),
					Threshold:   latLon{round7(lat + dLat), round7(lon + dLon)},
					End:         latLon{round7(lat - dLat), round7(lon - dLon)},
					ILSIcao:     r.text(ri, "SECONDARY_ILS_ICAO"),
				},
			})
		}
		if radiansLooking {
			// Several runways and not one heading above 6.3: either every runway at
			// this field points within six degrees of north, or HEADING is in
			// radians. The second is far likelier and produces a diagram rotated by
			// an arbitrary amount, which looks like an airport.
			warn("every runway heading is below 6.3 — HEADING may be RADIANS, not degrees")
		}
	}

	// --- Helipads ----------------------------------------------------------
	if b := e.block("HELIPAD"); b != nil {
		hi := b.index
		for _, r := range b.records {
			t := r.int(hi, "TYPE")
			s := r.int(hi, "SURFACE")
			doc.Helipads = append(doc.Helipads, helipadDoc{
				Lat: round7(r.val(hi, "LATITUDE")), Lon: round7(r.val(hi, "LONGITUDE")),
				ElevationFt: r.val(hi, "ALTITUDE") * metresToFeet,
				HeadingTrue: norm360(r.val(hi, "HEADING")),
				LengthFt:    r.val(hi, "LENGTH") * metresToFeet,
				WidthFt:     r.val(hi, "WIDTH") * metresToFeet,
				Surface:     s, SurfaceName: surfaceName(s),
				Type: t, TypeName: helipadTypeName(t),
			})
		}
	}

	// --- The taxi network --------------------------------------------------
	pointsBlk := e.block("TAXI_POINT")
	pathsBlk := e.block("TAXI_PATH")
	namesBlk := e.block("TAXI_NAME")
	parkBlk := e.block("TAXI_PARKING")

	// The taxiway name list, placed BY ITS OWN ItemIndex rather than by arrival
	// order.
	//
	// TAXI_PATH.NAME_INDEX indexes this list, and the two only line up if arrival
	// order is exactly the NAME_INDEX space — which assumes the simulator emits
	// the conventional empty index-0 sentinel as a record of its own. If it emits
	// only the non-empty names instead, appending gives every path its
	// NEIGHBOUR's designator, and the count check downstream cannot catch it
	// because N_TAXI_NAMES would exclude the sentinel too. So the index the record
	// carries is used, and where it cannot be (see below) that is said out loud.
	var names []string
	if namesBlk != nil {
		ni := namesBlk.index
		var byOrder []string
		highest, distinct := 0, true
		seen := map[uint32]bool{}
		for _, r := range namesBlk.records {
			byOrder = append(byOrder, r.text(ni, "NAME"))
			if seen[r.item] {
				distinct = false
			}
			seen[r.item] = true
			if int(r.item) > highest {
				highest = int(r.item)
			}
		}
		switch {
		case len(byOrder) == 0:
		case distinct && highest < len(byOrder)+64:
			// Indices vary and are not absurd, so they are a real field rather
			// than a word this file has mislocated in the header.
			names = make([]string, highest+1)
			for _, r := range namesBlk.records {
				names[int(r.item)] = r.text(ni, "NAME")
			}
		default:
			// Either every record claims the same index — which is what a
			// mislocated ItemIndex looks like — or one claims an index far past
			// the end of the list. Arrival order is the fallback, and it is the
			// assumption that was never checkable, so it is reported.
			names = byOrder
			warn("TAXI_NAME ItemIndex is not a usable list index (highest %d across %d "+
				"records); the names were joined to the paths BY ARRIVAL ORDER — verify a "+
				"taxiway designator before reading one back", highest, len(byOrder))
		}
		if len(names) > 0 && names[0] != "" {
			// Index 0 is conventionally the empty name and the join treats it as
			// "unnamed". A real designator sitting there means the list is not the
			// space NAME_INDEX is measured in, and every letter on the diagram is
			// out by one.
			warn("TAXI_NAME index 0 is %q rather than the conventional empty entry — "+
				"the NAME_INDEX join may be off by one; do not read a designator back "+
				"from this diagram", names[0])
		}
	}

	var localPoints []localPoint
	var points [][2]float64
	if pointsBlk != nil {
		pi := pointsBlk.index
		for _, r := range pointsBlk.records {
			east, north := r.val(pi, "BIAS_X"), r.val(pi, "BIAS_Z")
			localPoints = append(localPoints, localPoint{east, north})
			lat, lon := local(east, north)
			points = append(points, [2]float64{lat, lon}) // LAT FIRST
		}
	}

	var parkings []parkingDoc
	if parkBlk != nil {
		qi := parkBlk.index
		for _, r := range parkBlk.records {
			lat, lon := local(r.val(qi, "BIAS_X"), r.val(qi, "BIAS_Z"))
			t := r.int(qi, "TYPE")
			nameCode := r.int(qi, "NAME")
			number := r.int(qi, "NUMBER")
			label := parkingNameLabel(nameCode)
			ident := strings.TrimSpace(label)
			if number > 0 {
				ident = strings.TrimSpace(label + " " + strconv.Itoa(number))
			}
			parkings = append(parkings, parkingDoc{
				Lat: lat, Lon: lon,
				RadiusFt:    r.val(qi, "RADIUS") * metresToFeet,
				HeadingTrue: norm360(r.val(qi, "HEADING")),
				Type:        t, TypeName: parkingTypeName(t),
				Name: label, Number: number, Ident: ident,
				TaxiNames: []string{},
			})
		}
	}

	var paths []pathDoc
	parkingServedBy := make([]map[string]bool, len(parkings))
	if pathsBlk != nil {
		ti := pathsBlk.index
		droppedRange, droppedParking := 0, 0
		parkingOffsetNoted := false
		for _, r := range pathsBlk.records {
			kind := r.int(ti, "TYPE")
			start := r.int(ti, "START")
			end := r.int(ti, "END")
			nameIndex := r.int(ti, "NAME_INDEX")

			if start < 0 || start >= len(points) {
				droppedRange++
				continue
			}

			p := pathDoc{
				Type: kind, TypeName: pathTypeName(kind),
				From:      start,
				WidthFt:   r.val(ti, "WIDTH") * metresToFeet,
				NameIndex: nameIndex,
			}

			// THE JOIN THAT CATCHES PEOPLE OUT, done here rather than in the app.
			// Index 0 is conventionally the empty name, so it is reported as
			// "unnamed" — null, never "" and never index 0 used as a fallback. An
			// index outside the list is also null, because a wrong designator on a
			// taxiway is worse than no designator: it is what a pilot reads back.
			if nameIndex > 0 && nameIndex < len(names) && names[nameIndex] != "" {
				n := names[nameIndex]
				p.Name = &n
			}

			if kind == taxiPathParking {
				// The second documented trap: for a PARKING path, END indexes the
				// PARKING list, offset by the number of taxi points. Both hypotheses
				// are tried, because the offset is documented but unverified here,
				// and which one was used is reported once.
				idx := end - len(points)
				switch {
				case idx >= 0 && idx < len(parkings):
					// The documented behaviour. Recorded so the airport commits to
					// one convention: once the offset has resolved a path, a later
					// path that does not fit it is out of range, not a second
					// convention. Mixing the two would silently invent stands.
					parkingOffsetNoted = true
				case !parkingOffsetNoted && end >= 0 && end < len(parkings):
					idx = end
					parkingOffsetNoted = true
					warn("PARKING path END indexes the parking list DIRECTLY, " +
						"without the taxi-point offset — verify a stand position before trusting it")
				default:
					// Dropped, never clamped: a clamped index draws a segment running
					// to a real point somewhere else on the field, which reads as
					// corrupt geometry rather than as a join bug.
					droppedParking++
					continue
				}
				p.ToParking = &idx
				if p.Name != nil {
					if parkingServedBy[idx] == nil {
						parkingServedBy[idx] = map[string]bool{}
					}
					parkingServedBy[idx][*p.Name] = true
				}
			} else {
				if end < 0 || end >= len(points) {
					droppedRange++
					continue
				}
				to := end
				p.To = &to
			}

			if kind == taxiPathRunway {
				p.RunwayIdent = runwayIdent(r.int(ti, "RUNWAY_NUMBER"), r.int(ti, "RUNWAY_DESIGNATOR"))
			}
			paths = append(paths, p)
		}
		if droppedRange > 0 {
			warn("%d taxi paths dropped: an endpoint indexed outside the taxi-point list", droppedRange)
		}
		if droppedParking > 0 {
			warn("%d parking paths dropped: the end index matched neither the offset nor the direct parking list", droppedParking)
		}
	}
	for i := range parkings {
		if parkingServedBy[i] == nil {
			continue
		}
		for n := range parkingServedBy[i] {
			parkings[i].TaxiNames = append(parkings[i].TaxiNames, n)
		}
		sort.Strings(parkings[i].TaxiNames)
	}

	// A field with no taxi network omits `taxi` entirely, which is a valid and
	// cacheable answer — most small strips have none. It is not the same as a
	// failed fetch, and the app must not confuse the two.
	if len(points) > 0 || len(paths) > 0 || len(parkings) > 0 {
		if points == nil {
			points = [][2]float64{}
		}
		doc.Taxi = &taxiDoc{
			Names:    orEmptyStrings(names),
			Points:   points,
			Parkings: orEmptyParkings(parkings),
			Paths:    orEmptyPaths(paths),
		}
	}

	// --- The frame self-check ----------------------------------------------
	if msg := checkTaxiFrame(doc.Runways, localPoints, paths, refLat, refLon, perLat, perLon); msg != "" {
		warn("%s", msg)
	}

	// --- Counts, and whether this is the whole airport ----------------------
	doc.Airport.Counts = countsDoc{
		Runways:      len(doc.Runways),
		Frequencies:  len(doc.Frequencies),
		Helipads:     len(doc.Helipads),
		TaxiPoints:   len(points),
		TaxiPaths:    len(paths),
		TaxiNames:    len(names),
		TaxiParkings: len(parkings),
	}
	declared := countsDoc{
		Runways:      a.int(ai, "N_RUNWAYS"),
		Frequencies:  a.int(ai, "N_FREQUENCIES"),
		Helipads:     a.int(ai, "N_HELIPADS"),
		TaxiPoints:   a.int(ai, "N_TAXI_POINTS"),
		TaxiPaths:    a.int(ai, "N_TAXI_PATHS"),
		TaxiNames:    a.int(ai, "N_TAXI_NAMES"),
		TaxiParkings: a.int(ai, "N_TAXI_PARKINGS"),
	}
	doc.Airport.Declared = &declared
	doc.Complete = true
	// Paths are excluded from the comparison because this file legitimately drops
	// unresolvable ones; every other count should match exactly.
	for _, c := range []struct {
		what      string
		got, want int
	}{
		{"runways", doc.Airport.Counts.Runways, declared.Runways},
		{"frequencies", doc.Airport.Counts.Frequencies, declared.Frequencies},
		{"helipads", doc.Airport.Counts.Helipads, declared.Helipads},
		{"taxi points", doc.Airport.Counts.TaxiPoints, declared.TaxiPoints},
		{"taxi names", doc.Airport.Counts.TaxiNames, declared.TaxiNames},
		{"parking stands", doc.Airport.Counts.TaxiParkings, declared.TaxiParkings},
	} {
		if c.want > 0 && c.got != c.want {
			warn("%d %s arrived but the airport declares %d", c.got, c.what, c.want)
			doc.Complete = false
		}
	}
	if nonFinite > 0 {
		// A bias that decoded to NaN or an infinity is a wrong TAXI_POINT or
		// TAXI_PARKING layout, not a strange airport. The affected features sit on
		// the reference point, which is visibly wrong rather than plausibly wrong —
		// and the document is marked incomplete so nothing draws it as pavement.
		warn("%d taxi coordinates were not numbers and were collapsed onto the airport "+
			"reference — the TAXI_POINT or TAXI_PARKING field widths are wrong", nonFinite)
		doc.Complete = false
	}

	// The one ambiguity assign() cannot always settle from the record width alone:
	// TAXI_PARKING and TAXI_PATH are both 28 bytes. If each block's record count
	// matches the OTHER's declared count, that is what happened. Named explicitly,
	// because the generic mismatch above reads as missing pavement rather than as
	// two blocks read the wrong way round — and reported, never corrected, for the
	// same reason checkTaxiFrame reports rather than flips an axis.
	if parkBlk != nil && pathsBlk != nil && declared.TaxiParkings != declared.TaxiPaths &&
		len(parkBlk.records) == declared.TaxiPaths &&
		len(pathsBlk.records) == declared.TaxiParkings {
		warn("TAXI_PARKING and TAXI_PATH have the same record width and appear to have been " +
			"read the wrong way round: each block's record count matches the other's declared " +
			"count. Do not draw this diagram")
		doc.Complete = false
	}

	var raw *rawBlocks
	if e.job != nil && e.job.raw {
		raw = e.rawBlocks()
	}
	return doc, raw
}

func nonZero(v float64) float64 {
	if v == 0 {
		return 1
	}
	return v
}

func orEmptyStrings(v []string) []string {
	if v == nil {
		return []string{}
	}
	return v
}

func orEmptyParkings(v []parkingDoc) []parkingDoc {
	if v == nil {
		return []parkingDoc{}
	}
	return v
}

func orEmptyPaths(v []pathDoc) []pathDoc {
	if v == nil {
		return []pathDoc{}
	}
	return v
}

// checkTaxiFrame decides whether BIAS_X / BIAS_Z were interpreted the right way
// round, by testing them against something independently known.
//
// RUNWAY-type taxi paths run along the runways, and the RUNWAY block gives each
// runway's centre, heading and length in latitude and longitude — a completely
// separate source. So: project the runways into the same local metric frame,
// then score all four sign conventions by how far the runway-path endpoints land
// from the nearest runway centreline. If the assumed one is not the winner, the
// diagram would come out mirrored, which at a glance still looks like an
// airport. That is precisely the failure this is here to make loud.
//
// UNVERIFIED either way — this reports what it measured; it does not correct the
// data, because silently flipping an axis on a heuristic is how a bug becomes
// permanent.
// localPoint is a taxi point as the simulator gave it: metres east and north of
// the airport reference, before the tangent-plane conversion.
type localPoint struct{ east, north float64 }

func checkTaxiFrame(runways []runwayDoc, localPoints []localPoint,
	paths []pathDoc, refLat, refLon, perLat, perLon float64) string {

	if len(runways) == 0 || len(localPoints) == 0 || perLat == 0 || perLon == 0 {
		return ""
	}
	type seg struct{ x1, y1, x2, y2 float64 }
	var segs []seg
	for _, rw := range runways {
		cx := (rw.Lon - refLon) * perLon
		cy := (rw.Lat - refLat) * perLat
		half := rw.LengthFt / metresToFeet / 2
		dx := half * math.Sin(rw.HeadingTrue*math.Pi/180)
		dy := half * math.Cos(rw.HeadingTrue*math.Pi/180)
		segs = append(segs, seg{cx - dx, cy - dy, cx + dx, cy + dy})
	}

	var probes []int
	for _, p := range paths {
		if p.Type != taxiPathRunway {
			continue
		}
		probes = append(probes, p.From)
		if p.To != nil {
			probes = append(probes, *p.To)
		}
		if len(probes) >= 200 {
			break
		}
	}
	if len(probes) < 4 {
		return "" // not enough runway-type taxi paths to say anything
	}

	names := [4]string{"BIAS_X east, BIAS_Z north (assumed)", "BIAS_X east, BIAS_Z south",
		"BIAS_X west, BIAS_Z north", "BIAS_X west, BIAS_Z south"}
	signs := [4][2]float64{{1, 1}, {1, -1}, {-1, 1}, {-1, -1}}
	var score [4]float64
	for k, s := range signs {
		total := 0.0
		for _, i := range probes {
			if i < 0 || i >= len(localPoints) {
				continue
			}
			x := localPoints[i].east * s[0]
			y := localPoints[i].north * s[1]
			best := math.Inf(1)
			for _, g := range segs {
				if d := pointToSegment(x, y, g.x1, g.y1, g.x2, g.y2); d < best {
					best = d
				}
			}
			total += best
		}
		score[k] = total / float64(len(probes))
	}

	// How far off a centreline a point may sit and still be "on the runway".
	// A runway is at most about 60 m wide, and a RUNWAY-type taxi path runs down
	// the middle of it, so this is generous rather than tight.
	const onRunwayM = 30

	// The assumed frame already puts the pavement on the runways. Nothing to say
	// — and in particular nothing to say when another convention scores equally,
	// which happens whenever the field is symmetric about an axis. A ranked
	// comparison alone would flag every single-runway airport.
	if score[0] <= onRunwayM {
		return ""
	}

	best := 0
	for k := 1; k < 4; k++ {
		if score[k] < score[best] {
			best = k
		}
	}
	// Only speak when another convention is both good in absolute terms and
	// decisively better than the assumed one. Anything less is noise.
	if best != 0 && score[best] <= onRunwayM && score[best] < score[0]/4 {
		return fmt.Sprintf("frame check: taxi coordinates fit '%s' (mean %.0f m from the runway "+
			"centrelines) far better than the assumed frame (%.0f m) — the diagram is probably "+
			"mirrored and the sign convention in build() needs correcting",
			names[best], score[best], score[0])
	}
	if score[0] > 200 {
		// No convention puts the taxiways on the runways. That points at the bias
		// units, or at the reference point, rather than at the signs.
		return fmt.Sprintf("frame check: runway-type taxi paths sit a mean %.0f m from the "+
			"runway centrelines, and no sign convention fixes it (best %.0f m) — BIAS_X/BIAS_Z "+
			"may not be metres from the airport reference", score[0], score[best])
	}
	return ""
}

func pointToSegment(px, py, x1, y1, x2, y2 float64) float64 {
	dx, dy := x2-x1, y2-y1
	if dx == 0 && dy == 0 {
		return math.Hypot(px-x1, py-y1)
	}
	t := ((px-x1)*dx + (py-y1)*dy) / (dx*dx + dy*dy)
	t = math.Max(0, math.Min(1, t))
	return math.Hypot(px-(x1+t*dx), py-(y1+t*dy))
}

func (e *facilityExtraction) rawBlocks() *rawBlocks {
	out := &rawBlocks{
		Note: "Unconverted SimConnect fields, in definition order. Debug only: this is " +
			"how a wrong field name, a wrong width or a mis-mapped enum is identified " +
			"without a new bridge build.",
	}
	for _, b := range e.allBlocks() {
		fields := b.fields
		records := b.records
		rb := rawBlock{
			Block:          b.label(),
			SimConnectType: b.simType,
			Warnings:       b.warns,
			Records:        [][]any{},
		}
		if b.block == "" {
			// The one request covers every block, so a refusal belongs to the
			// airport rather than to any one of them.
			rb.Failed = e.failed
			rb.Warnings = append(append([]string{}, e.warns...), rb.Warnings...)
		}
		if !b.simTypeSet {
			rb.Warnings = append(rb.Warnings,
				"no record ever arrived for this block, so its SIMCONNECT_FACILITY_DATA_TYPE is still unknown")
		}
		for _, f := range fields {
			name := f.name
			if f.rejected {
				name += " (REJECTED)"
			}
			rb.Fields = append(rb.Fields, name)
		}
		// Capped: a large international has thousands of taxi points and the raw
		// view exists to spot a shifted field, which the first few rows show.
		for i, r := range records {
			if i >= 40 {
				rb.Warnings = append(rb.Warnings,
					fmt.Sprintf("raw view truncated at 40 of %d records", len(records)))
				break
			}
			row := make([]any, 0, len(fields))
			for j, f := range fields {
				if f.kind == fStr {
					row = append(row, r.s[j])
				} else if math.IsNaN(r.n[j]) {
					row = append(row, nil)
				} else {
					row = append(row, r.n[j])
				}
			}
			rb.Records = append(rb.Records, row)
		}
		out.Blocks = append(out.Blocks, rb)
	}
	return out
}

// ---------------------------------------------------------------------------
// The coded fields
//
// Every table here is read off the SDK and the legacy BGL format rather than
// observed, which is exactly why each value is shipped alongside its name: an
// unrecognised code becomes a number the app can still reason about, and a
// mis-mapped one can be corrected on the app side without a new bridge build.
// ---------------------------------------------------------------------------

const (
	taxiPathTaxi    = 1
	taxiPathRunway  = 2
	taxiPathParking = 3
)

func pathTypeName(v int) string {
	switch v {
	case 0:
		return "NONE"
	case taxiPathTaxi:
		return "TAXI"
	case taxiPathRunway:
		return "RUNWAY"
	case taxiPathParking:
		return "PARKING"
	case 4:
		return "PATH"
	case 5:
		return "CLOSED"
	case 6:
		return "VEHICLE"
	}
	return ""
}

// The surface codes are the long-standing BGL set. The Guide prints eight
// surface words — Hard, Turf, Sealed, Gravel, Dirt, Soft, Unknown, Water — and
// the mapping down to those belongs on the app side, where PRODUCT.md's boundary
// puts the instrument's vocabulary.
func surfaceName(v int) string {
	names := []string{
		"CONCRETE", "GRASS", "WATER", "GRASS_BUMPY", "ASPHALT",
		"SHORT_GRASS", "LONG_GRASS", "HARD_TURF", "SNOW", "ICE",
		"URBAN", "FOREST", "DIRT", "CORAL", "GRAVEL",
		"OIL_TREATED", "STEEL_MATS", "BITUMINOUS", "BRICK", "MACADAM",
		"PLANKS", "SAND", "SHALE", "TARMAC", "WRIGHT_FLYER_TRACK",
	}
	if v >= 0 && v < len(names) {
		return names[v]
	}
	if v == 254 || v == 255 {
		return "UNKNOWN"
	}
	return ""
}

func frequencyTypeName(v int) string {
	names := map[int]string{
		1: "ATIS", 2: "MULTICOM", 3: "UNICOM", 4: "CTAF", 5: "GROUND",
		6: "TOWER", 7: "CLEARANCE", 8: "APPROACH", 9: "DEPARTURE",
		10: "CENTER", 11: "FSS", 12: "AWOS", 13: "ASOS",
		14: "CLEARANCE_PRE_TAXI", 15: "REMOTE_CLEARANCE_DELIVERY",
	}
	return names[v]
}

func helipadTypeName(v int) string {
	names := []string{"NONE", "H", "SQUARE", "CIRCLE", "MEDICAL"}
	if v >= 0 && v < len(names) {
		return names[v]
	}
	return ""
}

func parkingTypeName(v int) string {
	names := []string{
		"NONE", "RAMP_GA", "RAMP_GA_SMALL", "RAMP_GA_MEDIUM", "RAMP_GA_LARGE",
		"RAMP_CARGO", "RAMP_MIL_CARGO", "RAMP_MIL_COMBAT",
		"GATE_SMALL", "GATE_MEDIUM", "GATE_HEAVY",
		"DOCK_GA", "FUEL", "VEHICLE", "RAMP_GA_EXTRA", "GATE_EXTRA",
	}
	if v >= 0 && v < len(names) {
		return names[v]
	}
	return ""
}

// parkingNameLabel turns the NAME enum into the words the stand is called by.
// Codes 12 upward are GATE A through GATE Z, which is why this is generated
// rather than tabulated.
func parkingNameLabel(v int) string {
	base := []string{
		"", "PARKING", "N PARKING", "NE PARKING", "E PARKING", "SE PARKING",
		"S PARKING", "SW PARKING", "W PARKING", "NW PARKING", "GATE", "DOCK",
	}
	if v >= 0 && v < len(base) {
		return base[v]
	}
	if v >= len(base) && v < len(base)+26 {
		return "GATE " + string(rune('A'+v-len(base)))
	}
	return ""
}

// designatorName and runwayIdent decode NUMBER + DESIGNATOR into the label
// painted on the pavement. NUMBER is not always a number: the enum continues
// past 36 into the compass names used by water and glider runways, which is why
// this cannot be a simple %02d.
func designatorName(v int) string {
	names := []string{"NONE", "LEFT", "RIGHT", "CENTER", "WATER", "A", "B"}
	if v >= 0 && v < len(names) {
		return names[v]
	}
	return ""
}

func designatorSuffix(v int) string {
	switch v {
	case 1:
		return "L"
	case 2:
		return "R"
	case 3:
		return "C"
	case 4:
		return "W"
	case 5:
		return "A"
	case 6:
		return "B"
	}
	return ""
}

func runwayIdent(number, designator int) string {
	var base string
	switch {
	case number >= 1 && number <= 36:
		base = fmt.Sprintf("%02d", number)
	case number >= 37 && number <= 44:
		base = []string{"N", "NE", "E", "SE", "S", "SW", "W", "NW"}[number-37]
	default:
		return ""
	}
	return base + designatorSuffix(designator)
}

// ---------------------------------------------------------------------------
// The service: cache, and the HTTP endpoint
// ---------------------------------------------------------------------------

type facilityJob struct {
	icao    string
	refresh bool
	raw     bool
	reply   chan facilityResult
}

type facilityResult struct {
	entry  *cachedAirport
	status int
	err    error
	// Carried on the failure paths, where there is no document to put it in.
	diag *facilityDiag
}

type cachedAirport struct {
	doc *facilityDoc
	// Only present for an airport extracted in this session; a document reloaded
	// from disk has no raw view, and says so rather than pretending.
	raw *rawBlocks
}

type facilityService struct {
	jobs chan *facilityJob

	// Owned by the dispatch loop, touched by nothing else.
	active     *facilityExtraction
	requestSeq uint32
	recvData   uint32
	recvEnd    uint32

	mu     sync.Mutex
	cache  map[string]*cachedAirport
	misses map[string]time.Time

	// Held only across the disk write, so a slow filesystem cannot block a lookup.
	writeMu sync.Mutex
	// Outstanding disk writes. A one-shot `-airport` run exits the moment it has
	// printed, and the write is now on a goroutine, so without this it could exit
	// before the cache file it just produced exists.
	writes sync.WaitGroup

	cacheDir   string
	lastSample atomic.Int64
}

func newFacilityService() *facilityService {
	f := &facilityService{
		// Buffered so a handful of concurrent fetches queue rather than block the
		// HTTP goroutine; the dispatch loop takes one at a time.
		jobs:   make(chan *facilityJob, 8),
		cache:  map[string]*cachedAirport{},
		misses: map[string]time.Time{},
	}
	if dir, err := os.UserCacheDir(); err == nil {
		f.cacheDir = filepath.Join(dir, "g1000-bridge", "airports")
		os.MkdirAll(f.cacheDir, 0o755)
	}
	return f
}

func (f *facilityService) lookup(icao string) *cachedAirport {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.cache[icao]
}

// waitForWrites blocks until every disk write has finished. Only for the exit
// path; the dispatch loop never calls it.
func (f *facilityService) waitForWrites() { f.writes.Wait() }

// publish makes an airport answerable. Cheap on purpose: it runs on the dispatch
// loop, which must not stop draining SimConnect's queue.
func (f *facilityService) publish(entry *cachedAirport) {
	f.mu.Lock()
	f.cache[entry.doc.ICAO] = entry
	delete(f.misses, entry.doc.ICAO)
	f.mu.Unlock()
}

// persist writes the disk copy. Called on a goroutine — see finish.
//
// The disk copy is the persistent layer, and it is a plain JSON file on purpose:
// the owner can open it in an editor, and deleting the folder is the escape
// hatch when an add-on airport replaces the stock one. Scenery carries no version
// token, so there is no better invalidation available than ?refresh=1 and this
// directory.
func (f *facilityService) persist(entry *cachedAirport) {
	f.mu.Lock()
	dir := f.cacheDir
	f.mu.Unlock()
	if dir == "" {
		return
	}
	body, err := json.MarshalIndent(entry.doc, "", "  ")
	if err != nil {
		// Said out loud. encoding/json refuses NaN and ±Inf, so this is what a
		// wrong field width looks like from here — and silently returning meant
		// the cache was simply never written and nothing ever said why.
		fmt.Fprintf(os.Stderr, "  airport %s: could not encode for the disk cache — %v\n",
			entry.doc.ICAO, err)
		return
	}
	// One writer at a time. Two extractions of the SAME ident would otherwise
	// share a temporary path and interleave inside it.
	f.writeMu.Lock()
	defer f.writeMu.Unlock()
	tmp := filepath.Join(dir, entry.doc.ICAO+".json.tmp")
	final := filepath.Join(dir, entry.doc.ICAO+".json")
	if err := os.WriteFile(tmp, body, 0o644); err != nil {
		fmt.Fprintf(os.Stderr, "  airport %s: could not write the disk cache — %v\n",
			entry.doc.ICAO, err)
		return
	}
	// Written then renamed, so a cache file is never half a document: a truncated
	// airport that parses is the same class of failure as a partial one served
	// over the wire.
	os.Remove(final)
	os.Rename(tmp, final)
}

func (f *facilityService) loadFromDisk(icao string) *cachedAirport {
	f.mu.Lock()
	dir := f.cacheDir
	f.mu.Unlock()
	if dir == "" {
		return nil
	}
	body, err := os.ReadFile(filepath.Join(dir, icao+".json"))
	if err != nil {
		return nil
	}
	var doc facilityDoc
	if json.Unmarshal(body, &doc) != nil || doc.Schema != facilitySchema || doc.ICAO != icao {
		return nil
	}
	entry := &cachedAirport{doc: &doc}
	f.mu.Lock()
	f.cache[icao] = entry
	f.mu.Unlock()
	return entry
}

func (f *facilityService) recordMiss(icao string) {
	f.mu.Lock()
	f.misses[icao] = time.Now()
	f.mu.Unlock()
}

func (f *facilityService) recentMiss(icao string) bool {
	f.mu.Lock()
	defer f.mu.Unlock()
	at, ok := f.misses[icao]
	if !ok {
		return false
	}
	if time.Since(at) > facilityMissTTL {
		delete(f.misses, icao)
		return false
	}
	return true
}

func (f *facilityService) cachedIdents() []string {
	f.mu.Lock()
	dir := f.cacheDir
	seen := map[string]bool{}
	for k := range f.cache {
		seen[k] = true
	}
	f.mu.Unlock()
	if dir != "" {
		if entries, err := os.ReadDir(dir); err == nil {
			for _, e := range entries {
				if name := strings.TrimSuffix(e.Name(), ".json"); name != e.Name() {
					seen[name] = true
				}
			}
		}
	}
	out := make([]string, 0, len(seen))
	for k := range seen {
		out = append(out, k)
	}
	sort.Strings(out)
	return out
}

// fetch resolves one ICAO: memory, then disk, then the simulator.
func (f *facilityService) fetch(icao string, refresh, raw bool) (*cachedAirport, *facilityDiag, int, error) {
	if !refresh {
		if c := f.lookup(icao); c != nil && (!raw || c.raw != nil) {
			return c, nil, http.StatusOK, nil
		}
		if c := f.loadFromDisk(icao); c != nil && !raw {
			return c, nil, http.StatusOK, nil
		}
		if f.recentMiss(icao) {
			return nil, nil, http.StatusNotFound, errors.New("airport not found in loaded scenery")
		}
	}

	reply := make(chan facilityResult, 1)
	select {
	case f.jobs <- &facilityJob{icao: icao, refresh: refresh, raw: raw, reply: reply}:
	case <-time.After(5 * time.Second):
		return nil, nil, http.StatusServiceUnavailable, errors.New("bridge busy — too many airport requests queued")
	}
	select {
	case res := <-reply:
		if res.err != nil {
			return nil, res.diag, res.status, res.err
		}
		return res.entry, nil, http.StatusOK, nil
	case <-time.After(facilityTimeout + 20*time.Second):
		// The dispatch loop should always answer within its own budget; this is
		// the backstop that stops a wedged loop hanging an HTTP connection open
		// forever, which the app would read as an indefinite spinner.
		return nil, nil, http.StatusGatewayTimeout, errors.New("the bridge did not answer in time")
	}
}

// validICAO is the gate in front of both SimConnect and the filesystem.
//
// The ident becomes a filename, so it is a path-traversal vector: everything
// outside this character set is refused before the string is used for anything
// at all. GET /airport/..%2f..%2f… must be a 400, never a file read.
func validICAO(s string) bool {
	if len(s) < 2 || len(s) > 8 {
		return false
	}
	for _, c := range s {
		if (c < 'A' || c > 'Z') && (c < '0' || c > '9') {
			return false
		}
	}
	return true
}

func (f *facilityService) serve() {
	ln, err := net.Listen("tcp", fmt.Sprintf(":%d", facilityPort))
	if err != nil {
		fmt.Fprintf(os.Stderr, "airport data unavailable: could not listen on TCP %d: %v\n",
			facilityPort, err)
		return
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/health", f.handleHealth)
	mux.HandleFunc("/airport/", f.handleAirport)
	mux.HandleFunc("/", f.handleIndex)
	srv := &http.Server{Handler: mux, ReadHeaderTimeout: 5 * time.Second}
	go srv.Serve(ln)

	fmt.Printf("Serving airport data on TCP %d:\n", facilityPort)
	for _, host := range localAddresses() {
		fmt.Printf("    http://%s:%d/airport/KSFO\n", host, facilityPort)
	}
	// Windows prompts on the first TCP bind, and a dismissed prompt fails
	// silently: telemetry keeps flowing on UDP while this port is unreachable,
	// which reads as "the app is broken" rather than "a dialog was closed".
	fmt.Println("  Windows will ask to allow this the first time. If it was declined, curl the")
	fmt.Println("  localhost URL — that bypasses the firewall and isolates the fault.")
	if f.cacheDir != "" {
		fmt.Printf("  Cached airports: %s   (delete a file, or add ?refresh=1, to re-extract)\n", f.cacheDir)
	}
}

func localAddresses() []string {
	out := []string{"localhost"}
	addrs, err := net.InterfaceAddrs()
	if err != nil {
		return out
	}
	for _, a := range addrs {
		if ipn, ok := a.(*net.IPNet); ok && !ipn.IP.IsLoopback() && ipn.IP.To4() != nil {
			out = append(out, ipn.IP.String())
		}
	}
	return out
}

func (f *facilityService) handleIndex(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Content-Type", "text/plain; charset=utf-8")
	fmt.Fprintf(w, "%s — airport data\n\n", bridgeVersion)
	fmt.Fprintln(w, "GET /health                     what this is, and what is cached")
	fmt.Fprintln(w, "GET /airport/KSFO               the whole airport")
	fmt.Fprintln(w, "GET /airport/KSFO?fields=info   without the taxi network")
	fmt.Fprintln(w, "GET /airport/KSFO?pretty=1      indented")
	fmt.Fprintln(w, "GET /airport/KSFO?refresh=1     ignore the cache and re-extract")
	fmt.Fprintln(w, "GET /airport/KSFO?raw=1         plus the unconverted SimConnect fields")
	fmt.Fprintln(w, "\nRead-only. There is no write path and there never will be.")
}

func (f *facilityService) handleHealth(w http.ResponseWriter, r *http.Request) {
	last := f.lastSample.Load()
	body, _ := json.MarshalIndent(struct {
		Bridge   string   `json:"bridge"`
		Schema   int      `json:"schema"`
		Sim      bool     `json:"sim"`
		CacheDir string   `json:"cacheDir"`
		Cached   []string `json:"cached"`
	}{
		Bridge: bridgeVersion,
		Schema: facilitySchema,
		// Whether the simulator is actually delivering frames — not merely whether
		// this program is running. The app has to be able to tell "bridge
		// reachable, sim asleep" from "bridge unreachable".
		Sim:      last != 0 && time.Since(time.Unix(0, last)) < 5*time.Second,
		CacheDir: f.cacheDir,
		Cached:   f.cachedIdents(),
	}, "", "  ")
	writeFacilityJSON(w, r, http.StatusOK, append(body, '\n'))
}

func (f *facilityService) handleAirport(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet && r.Method != http.MethodHead {
		writeFacilityError(w, r, http.StatusMethodNotAllowed, "", "read-only endpoint", nil)
		return
	}
	icao := strings.ToUpper(strings.TrimPrefix(r.URL.Path, "/airport/"))
	if !validICAO(icao) {
		writeFacilityError(w, r, http.StatusBadRequest, "",
			"ident must be 2 to 8 characters, A-Z and 0-9 only", nil)
		return
	}
	q := r.URL.Query()
	entry, diag, status, err := f.fetch(icao, q.Get("refresh") != "", q.Get("raw") != "")
	if err != nil {
		// The observations ride the error body, so `curl .../KUES` diagnoses
		// itself instead of only reporting that it did not work.
		writeFacilityError(w, r, status, icao, err.Error(), diag)
		return
	}
	body, err := renderFacility(entry, q.Get("fields") == "info", q.Get("pretty") != "", q.Get("raw") != "")
	if err != nil {
		writeFacilityError(w, r, http.StatusInternalServerError, icao, "could not encode the airport", nil)
		return
	}
	writeFacilityJSON(w, r, http.StatusOK, body)
}

// renderFacility marshals one view of a cached airport.
//
// ?fields=info returns the identical document with `taxi` omitted, so the
// information page and the diagram share one Swift model and one decode path;
// the airport information view needs about two kilobytes, not four hundred.
func renderFacility(entry *cachedAirport, infoOnly, pretty, raw bool) ([]byte, error) {
	view := *entry.doc // shallow copy: only the two pointer fields are altered
	if infoOnly {
		view.Taxi = nil
	}
	view.Raw = nil
	if raw {
		if entry.raw != nil {
			view.Raw = entry.raw
		} else {
			view.Warnings = append(append([]string{}, view.Warnings...),
				"raw view unavailable: this document came from the cache. Add ?refresh=1 to re-extract with it.")
		}
	}
	if pretty {
		return json.MarshalIndent(view, "", "  ")
	}
	return json.Marshal(view)
}

// writeFacilityError uses one envelope for every non-2xx, so the app has a
// single decode path for failure. It never echoes a filesystem path.
func writeFacilityError(w http.ResponseWriter, r *http.Request, status int, icao, msg string,
	diag *facilityDiag) {
	body, _ := json.MarshalIndent(struct {
		Error string `json:"error"`
		ICAO  string `json:"icao,omitempty"`
		// What arrived on the wire, when the failure was an extraction rather than
		// a bad request. This is the only channel a 404 or a 502 has.
		Observed *facilityDiag `json:"observed,omitempty"`
	}{Error: msg, ICAO: icao, Observed: diag}, "", "  ")
	writeFacilityJSON(w, r, status, append(body, '\n'))
}

func writeFacilityJSON(w http.ResponseWriter, r *http.Request, status int, body []byte) {
	h := w.Header()
	h.Set("Content-Type", "application/json; charset=utf-8")
	h.Set("Cache-Control", "no-cache")

	// The ETag is over the body the client would receive uncompressed, so a
	// second visit to the same field is a 304 whether or not gzip was negotiated.
	sum := sha256.Sum256(body)
	etag := `"` + hex.EncodeToString(sum[:16]) + `"`
	h.Set("ETag", etag)
	if status == http.StatusOK && strings.Contains(r.Header.Get("If-None-Match"), etag) {
		w.WriteHeader(http.StatusNotModified)
		return
	}

	// Gzip roughly quarters a taxi network. URLSession sends Accept-Encoding and
	// decodes transparently; curl without --compressed does not ask, and still
	// gets readable text.
	if status == http.StatusOK && len(body) > 1024 &&
		strings.Contains(r.Header.Get("Accept-Encoding"), "gzip") {
		h.Set("Content-Encoding", "gzip")
		h.Set("Vary", "Accept-Encoding")
		w.WriteHeader(status)
		zw, err := gzip.NewWriterLevel(w, gzip.BestSpeed)
		if err != nil {
			return
		}
		zw.Write(body)
		zw.Close()
		return
	}
	h.Set("Content-Length", strconv.Itoa(len(body)))
	w.WriteHeader(status)
	w.Write(body)
}

// printFacilityResult backs -airport, which is how the field tables in this file
// get checked: extract one airport on the machine that has the simulator, and
// read the raw view for a field that has shifted or an enum that is wrong.
func printFacilityResult(res facilityResult) {
	if res.err != nil {
		fmt.Fprintf(os.Stderr, "\n%d — %v\n", res.status, res.err)
		// The observations, in full and machine-readable, including the first
		// bytes of every distinct record. -airport exists to check the field
		// tables, and it is worth the most on the run where they are wrong.
		if res.diag != nil {
			if body, err := json.MarshalIndent(res.diag, "", "  "); err == nil {
				fmt.Println()
				os.Stdout.Write(body)
				fmt.Println()
			}
		}
		pause()
		return
	}
	body, err := renderFacility(res.entry, false, true, true)
	if err != nil {
		fmt.Fprintln(os.Stderr, "could not encode the airport:", err)
		pause()
		return
	}
	fmt.Println()
	os.Stdout.Write(body)
	fmt.Println()
	if len(res.entry.doc.Warnings) > 0 {
		fmt.Fprintf(os.Stderr, "\n%d warning(s) — read them before trusting the diagram.\n",
			len(res.entry.doc.Warnings))
	}
}
