# simconnect-g1000

Sends full flight data from Microsoft Flight Simulator to a G1000 glass-cockpit
app on your iPad or iPhone, over your local network.

**[Download g1000-bridge.exe →](../../releases/latest)**

One file. No installer, no runtime, no Python. Copy it to the PC running the
simulator and double-click it.

---

## Why this exists

Every existing MSFS-to-tablet bridge — FS2FF, EFBConnect, MSFS2020 GPS Out —
implements ForeFlight's UDP specification. That spec carries **position,
attitude and traffic**, and has no sentence for **air data**.

So none of them can send indicated airspeed, indicated altitude, or vertical
speed. An app that only wants to draw a moving map is fine with that. A glass
cockpit is not: without air data its airspeed tape, altimeter and VSI have
nothing real to show, and a faithful one will draw an air-data-computer failure
rather than substitute groundspeed and GPS altitude for values they are not.

This bridge adds the missing piece. It reads the simulator through SimConnect
and emits the standard `XGPS` and `XATT` sentences **plus** an `XADC` sentence
carrying indicated airspeed, indicated altitude, vertical speed, altimeter
setting, outside air temperature, true airspeed and the slip/skid ball.

## Using it

```
g1000-bridge.exe                    broadcast to the whole network (default)
g1000-bridge.exe -watch             print live values, send nothing
g1000-bridge.exe -to 192.168.1.42   send to one device instead
g1000-bridge.exe -rate 20           packets per second (default 10)
```

Broadcasting is the default because it needs no configuration at either end:
start the simulator, run this, and every device on the network running the app
picks it up. There are no addresses to type in.

If your network blocks broadcast — guest networks and "client isolation" on
some routers do — use `-to` with the address the app shows under its Sim Link
settings.

## Check it before you fly with it

Run `g1000-bridge.exe -watch` once, with the aircraft in a known attitude, and
confirm the values match the simulator's own instruments.

Two sign conventions have caught out everyone who has written one of these:
the simulator reports **pitch positive nose-down** and **bank positive rolling
left**. This bridge negates both, so nose-up and right-bank should read
positive. If either is inverted, it is a one-character fix in the `simvars`
table at the top of `main.go`.

Values that are wildly wrong rather than subtly wrong mean the payload offset
is off — it fails loudly on purpose.

## Requirements

- Windows x64
- Microsoft Flight Simulator, running and loaded into a flight
- `SimConnect.dll`, which ships with the simulator

Nothing else. No FSUIPC, no Python, no .NET.

## Building it yourself

The source is here so you can read what an unsigned executable does before you
run it, and rebuild it if you would rather not trust a binary from the internet.

```sh
./build.sh
```

Go cross-compiles, so this works from Windows, macOS or Linux and produces the
same standalone `.exe` either way. No CGO, no dependencies.

## The protocol

Plain ASCII over UDP on port 49002, newline separated, one or more sentences
per datagram — the same transport ForeFlight-format bridges use.

```
XGPS<src>,<lon>,<lat>,<alt_m>,<track_true>,<groundspeed_ms>
XATT<src>,<heading_true>,<pitch_deg>,<roll_deg>
XADC<src>,<ias_kt>,<alt_ind_ft>,<vs_fpm>,<baro_inhg>,<oat_c>,<slip_g>,<tas_kt>
```

`XGPS` and `XATT` are ForeFlight's, unchanged, so anything already speaking that
protocol keeps working. `XADC` is the addition. Receivers should match on the
four-character **prefix** and ignore the source suffix.

Fields 1–3 of `XADC` are required together; the rest are optional and trailing.
A receiver that gets only some of them should treat the source as having no air
data rather than using a partial set.

## Licence

MIT.
