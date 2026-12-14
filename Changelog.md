## Unreleased

- A status packet from another motor than the one asked says so on both protocols:
  `Incorrect id (11 instead of 10)`, the motor that answered, then the one asked. Protocol
  v1 reported a bare `Parsing error`, and protocol v2 gave the two ids the other way
  round. A sync read where a motor is silent names it and the motor that answered in its
  place: `motor 10: Incorrect id (11 instead of 10)`.
- A read answered with another number of bytes than it asked for is an error, where the
  answer used to be handed on as it came. `DynamixelProtocolHandler::read`,
  `read_with_error`, `sync_read` and `sync_read_with_error` check it, so every read built
  on them does, on Rust and on Python: the typed accessors (`read_present_position`,
  `sync_read_present_position`, ...), which panicked on such an answer, and
  `read_register`, `sync_read_register` and the `Bus` reads, which decoded it as a number
  (0 for an answer without data). The error is an `io::Error` of kind `InvalidData`
  saying what arrived and giving the motor's error field, `expected 2 bytes, got 0 (no
  error)`, and carrying them as a new `ResponseSizeError { expected, got, status }`,
  which `ResponseSizeError::from_error` takes out of the error of any of these reads; a
  sync read names the motor, as any `SyncReadError`; and `with_retries` tries
  it again, like a timeout. Such an answer is the status packet of an earlier instruction
  arriving late, or a motor answering with its error field alone.
- STS3215: a speed of `0x8000`, the sign bit with no magnitude, reads as 0 through
  `read_present_speed`, `read_goal_speed` and their aliases. It read as 32768 steps per
  second forwards, about 50 rad/s, where `read_register` gave 0 for the same bytes.
- Orbita 2D and 3D Poulpe: `write_target_position_fb` returns an error when the feedback
  is not the 8 or 12 bytes it is built from, `expected 8 bytes of feedback, got 0`, where
  it panicked. A write acknowledged without feedback is such an answer.
- SCS0009 and SCS0043: `write_max_torque_limit` keeps the tenths of a percent. The value
  was cut to a whole percent before being scaled to the register, which counts tenths, so
  55.5 % was written as 55.0 % and a limit read then written back changed unless it was a
  whole percent (900 of the 1001 register values). Values are rounded to the nearest tenth
  and still stop at 0 and 100 %.
- Round, instead of truncating, when converting a position, speed, offset, load, current,
  PWM, voltage or temperature back to its raw register value, so a value read and written
  back is the same raw value: `c.write_goal_position(id, c.read_present_position(id)[0])` moved one
  MX or STS3215 position in seven one step (0.088°) down (#172). Covers the
  `AnglePosition` of the AX, MX, XL330, SCS0009 and SCS0043, the STS3215 `Velocity` and
  `Offset`, the SCS0009 `Velocity` and the `conv` helpers of the AX, MX, XL-320 and XL330.
  A value halfway between two steps now goes to the step away from zero: 50 % of a
  torque limit is 512 instead of 511, an STS3215 offset of π/2 is 1024 instead of 1023.
  The AX and XL-320 positions are capped at 1023 (150° itself is out of their range) and
  the STS3215 offset magnitude at 2047, so a value just past ±π no longer spills into the
  sign bit. The XL330 and MX positions (the MX conversion is also used by the STS3215) are
  not capped, since they also cover the multi-turn and extended position ranges: within
  half a step (0.044°) under +π, a position now converts to 4096 where it gave 4095. In single-turn
  position mode the valid range is 0 to 4095 and the servo refuses that write with a data
  limit error, so callers working near ±π in that mode should stay within range.

## Version 1.16.0

- Add the STS3215 `async_write_flag` register (address 64, read-only), filling the gap
  between `present_temperature` and `status` so `Bus::sync_read_block` can read the
  STS3215 telemetry from 56 to 65 in one transaction.
- Register the Feetech STS3032 under the STS3215 definition, with model number 521.
  The bytes at address 3 are a servo version, not a unique id: the STS3032 answers the
  same 9, 2 as the STS3036 (Feetech's FD shows 2306 for both), so `ServoKind::try_from(521)`
  still resolves to the STS3036, and `find_model("sts3032")` returns 521 and the STS3215
  definition.

## Version 1.15.0

- `Bus::sync_read_block` and `sync_read_block_with_error` (also on Python) read contiguous
  named registers in address order, grouping motors by protocol and range and returning
  them in the order asked.
- `reset_parameters_keep_id` on `Bus`, `ServoDefinition` and the per-servo controllers
  resets parameters to factory defaults, clearing calibration and keeping the motor ID.
  The Rust and Python bus and controllers check that the model is supported, torque is
  off and EEPROM is unlocked. An STS3215 (model 777, firmware 3.10) acknowledged the
  command on hardware.

## Version 1.14.0

- Resetting the turn count a servo keeps past its encoder's zero, torque on or off: a
  joint moved by hand through that boundary reports its position a turn away from its
  limits and, once the torque is on, drives a whole turn to a goal. The other registers
  are kept, and a power cycle clears the count as well.
  `DynamixelProtocolHandler::reset_turn_count` sends Feetech's RESET (0x0A, a Feetech
  extension of protocol v1) or Dynamixel's Clear (0x10 with the Clear Multi-Turn
  parameters on protocol v2, waited for up to `CLEAR_TIMEOUT`); each controller's
  `reset_turn_count(id)` and `ServoDefinition::reset_turn_count` refuse it before the
  bus on a servo whose new `ServoInfo::supports_turn_count_reset`
  (`supports_turn_count_reset` on Python) is false, and `Bus::reset_turn_count(ids,
  retries)` tries every motor and reports the ones that failed, as `set_torque` does.
  True on the STS3215 and XL330 definitions, both checked on hardware; false elsewhere
  until checked (Clear needs an X-series firmware of v42 or later). Send it with the
  torque off.
- `Bus::sync_read_raw_with_error` (also on the Python `Bus`) reads `length` raw bytes at
  `addr` from several motors, with each one's status error field, in the order asked: one
  Sync Read per protocol, one read per id for a group with a motor that has no Sync Read.
  The bytes are not decoded: the range must mean the same thing on every motor.
- Register the Feetech STS3235 (model number 2057) under the STS3215 definition: it
  reads and moves through the STS3215 control table.

## Version 1.13.1

- Python: `ServoDefinition.refuses(status)` tells a refusal from an alarm in the error
  field the `*_with_error` reads and writes return, as `ServoDefinition::refuses` does in
  Rust, so a Python caller fails an access only when the motor refused it.

## Version 1.13.0

- `Bus::set_torque`, `change_id` and `change_baudrate` (and the torque off and lock opening
  ahead of the last two) check the error field of each answer: a motor that refuses the
  write has failed, with a new `StatusPacketError` (its id and `StatusError`;
  `RuntimeError` on Python), where they used to report success. `set_torque` lists it
  with the motors that failed, and like a `RegisterError` it is not retried. An alarm in
  an answer (overload, temperature, voltage, the v2 alert bit) is not a refusal.
- `ServoDefinition::refuses` tells a refusal from an alarm: an error number on protocol
  v2, an instruction, checksum or range error on protocol v1, never on a servo whose new
  `status_alarms_only` says its status byte only reports alarms, as the Feetech servos.

## Version 1.12.0

- A failed sync read names the motor: the error is a `SyncReadError { id, cause }`
  (reached with `downcast_ref`, and printed `motor 12: Timeout error`). A plain sync read
  names the motor whose status packet did not come back. A fast sync read names the first
  motor whose block is not there as asked, read from what arrived before the timeout,
  which used to be thrown away: missing, cut short, out of order (`Incorrect id`) or
  failing its CRC. A packet where nothing came back names the first motor, whose block
  carries the header. A fast sync read that times out now reports `TimeoutError` as that
  cause, where it used to return the port's `io::Error`; an I/O error other than a
  timeout is still returned as it is.
- Register the Feetech STS3036 (model number 521) under the STS3215 definition: an
  ST-3036-C001 answers with that number and reads and moves through the STS3215 control
  table (checked on one servo at 6 V and 1 Mbps).

## Version 1.11.0

- `find_model(name)` returns the model number of a servo model and the definition that
  covers it, from the registry (`DEFINITIONS` lists every definition). Names compare
  without case, hyphens or underscores, so LeRobot's `xl330-m288` finds `XL330M288`.
  `ServoDefinition` gains `models`, the (name, model number) pairs it covers, and on
  Python `find_model` plus `models`, `resolution`, `word_order`, `supports_sync_read`,
  `baudrates`, `registers()` and `register(name)` on `ServoDefinition`, so code holding a
  definition (what a `Bus` takes) needs no controller class.
- Three more facts a definition can state, ahead of `encoding:`: `factory_baudrate:`,
  `homing_offset_sign:` (`present = actual + sign * homing_offset`) and
  `operating_modes: [(position, 0), ...]`, the values of the operating mode register by
  name. A sign without a `homing_offset` register, or modes without an `operating_mode`
  register, fail the build. Filled in for the STS3215 (1 Mbps, -1; position, velocity,
  pwm, step), the SCS0009 (1 Mbps) and the XL330 and XL430 (57.6 kbps, +1; the X-series
  modes, of which the XL430-W250 refuses the current ones). On `ServoInfo`, and on Python
  as `ServoDefinition` getters.
- `Bus::set_torque(ids, enabled, retries)` turns the torque of every motor asked on or off,
  trying each one even after another fails, and returns the motors that failed with
  their error (`{id: message}` on Python, empty when all went through). On servos whose
  definition says `eeprom_lock: true` (STS3215, SCS0009), the lock follows the torque:
  closed with it on, open with it off. The new fact is on `ServoInfo` and the Python
  `ServoDefinition`; it fails the build on a servo without a `lock` register.
- Python: `Bus.is_open`, and `Bus` as a context manager: `with Bus(...) as bus:` releases
  the serial port on the way out, an exception raised in the block included.
- `DynamixelProtocolHandler::broadcast_ping` pings every motor at once and returns the ids
  that answer, listening for `broadcast_ping_window(baudrate)`: the status packets of
  every possible id, 3 ms of turn per id and 16 ms for a USB adapter's latency timer, the
  window the vendor SDKs use (about 0.8 s at 1 Mbps). Protocol v2 Dynamixel and Feetech
  STS answer it; protocol v1 Dynamixel and Feetech SCS do not. What arrives in the window
  is parsed once it closes, resyncing on the next header past anything that does not
  frame a status packet (a stray byte, a packet cut short), as the Dynamixel SDK does, so
  it costs that packet and not the motors after it.
- A protocol v1 status packet with a bad checksum no longer prints to stdout; it is still
  a `ChecksumError`.
- `broadcast_scan(ids)` / `broadcast_scan_all()` on `ServoDefinition`, the controllers and
  `Bus` (`broadcast_scan(ids=None)` on Python): which ids answer, found with one broadcast
  ping, then the model number of each id asked that answered, read under the port's own
  timeout. The ping's window does not shrink with the number of ids, so `scan` stays the
  fast way to check a few ids and is unchanged; `broadcast_scan` is for sweeping many,
  and for USB adapters whose latency timer outlasts `scan`'s short timeout. Servos state
  `supports_broadcast_ping: true` (STS3215, XL320, XL330, XL430) on `ServoInfo`, the
  Python controller classes and `ServoDefinition`; on any other, `broadcast_scan` is a
  `RegisterError::BroadcastPing` (`ValueError` on Python) and nothing is sent.
- `change_id(definition, id, new_id)` and `change_baudrate(definition, id, baudrate)` on
  `ServoDefinition` and `Bus` (and the Python `Bus`): torque off and, on servos with a
  lock register, lock open, then the write. The baud rate is given in bauds and written
  as the value the definition's `baudrates` lists for it; a rate it does not list is a
  `RegisterError::Baudrate` (`ValueError` on Python) and nothing is sent; the port stays
  at its rate, for the caller to switch with `set_baudrate`. Like `scan`, both reach
  motors the bus does not have.
- Python: `baudrates()` (slowest first) and `models()` (by name) on the controller classes
  return their dict in a fixed order, like the `ServoDefinition` getters. They came from
  a `HashMap`, so the order changed from one process to the next, and so did the order in
  which a caller trying each baud rate found a motor.

## Version 1.10.0

- Register the model numbers of the X-series servos that share an existing definition:
  XC330-T181 and XC330-T288 under XL330; XC430-W150, XM430-W350, XM540-W270 and
  XH540-W150 under XL430, whose definition is the XM430 control table. On the Feetech
  side, STS3250 and SM8512BL join STS3215, and the STS3215 model number is corrected to
  777: bytes 9 and 3 at address 3 read little-endian (the STS byte order), as LeRobot's
  handshake reads them; 2307 was the same bytes swapped and never matched.
- STS3215 and SCS0009: add the firmware version bytes and the factory block (moving
  velocity threshold, DTs, velocity unit factor, Hts and maximum velocity limit on the
  STS3215; acceleration, sync write flag, PWM maximum step, and the velocity threshold and
  limits on the SCS0009). Registers that exist on Dynamixel servos under another name get
  that name as a second name: `model_number`, `baud_rate`, `min_position_limit`,
  `max_position_limit`, `homing_offset`, `operating_mode`, `goal_velocity`,
  `present_velocity`. Same address, size and access; the original names stay.
- Feetech SCS0009: the model number is 1284, not 1280: bytes 5 and 4 at address 3, read
  big-endian as the SCS series stores words. LeRobot has checked the 16 SCS0009 of its
  HopeJR hand against 1284 at every connection.
- Servo definitions can state what a raw-address caller needs to know beyond the
  registers, with `resolution:`, `word_order:`, `supports_sync_read:`, `baudrates:` and
  `encoding:` entries ahead of the `reg:` list, all optional. They fill a `ServoInfo`
  (`INFO` on each servo module) and an `encoding` on every `RegisterInfo`: unsigned,
  two's complement, or sign-magnitude with its sign bit, taken from the register's
  integer type unless the definition says otherwise; an `encoding:` entry that names no
  register of the servo fails the build. Each servo module also gets
  `MODELS`, the (name, model number) pairs its registry entry lists. Filled in for the
  Feetech STS3215 and SCS0009 (big-endian, no Sync Read; speeds and load sign-magnitude
  on both) and the Dynamixel XL330 and XL430, resolution alone for MX, AX and XL320.
- Python: `resolution()`, `word_order()`, `supports_sync_read()`, `baudrates()` and
  `models()` on every controller class, static like `registers()`, and `encoding` /
  `sign_bit` on `RegisterInfo`.
- `set_baudrate(baudrate)` and `set_timeout(duration)` on every controller, and on the
  Python classes with the timeout in seconds like the constructor's (a negative, NaN or
  infinite one raises `ValueError`). Both change the
  open port in place. A caller probing a bus at each rate a motor might be at, or
  shortening the timeout for an ID sweep, no longer has to close the controller and
  build a new one, which on Python could fail on a port still held by a traceback.
- Integer access to registers chosen by name: `read_register(id, name)`,
  `write_register(id, name, value)`, `sync_read_register(ids, name)` and
  `sync_write_register(ids, name, values)` on every controller, plus `_with_error`
  variants of the first three carrying the status packet's error field. They apply
  what the definition states about the register: the bytes go in the servo's word
  order (a big-endian servo swaps the two bytes of each 16-bit word, low word first)
  and the sign follows the register's encoding, so a Feetech sign-magnitude offset
  reads as `-709` and writes back as `0x0AC5`. A value that does not fit the register,
  or a name the servo does not define, fails before anything reaches the bus
  (`RegisterError`, a `ValueError` on Python). The same eight methods exist on the
  Python classes and release the GIL like the raw ones. `WordOrder::to_bytes` / `from_bytes`, `Encoding::encode` /
  `decode` and `RegisterInfo::encode` / `decode` are public for callers holding their
  own bytes.
- `scan(ids)` on every controller: which of `ids` answer, with their model number, as
  one Model Number read per id. The sweep runs under a read timeout sized to the baud
  rate (`servo::scan_timeout`: 320 bits of wire time, 5 ms at least) so that absent ids
  do not each cost the port's timeout, and puts the timeout back afterwards. On Python
  it returns `{id: model number}` and releases the GIL for the whole sweep. `scan_all()`,
  and `scan()` without ids on Python, sweep every id the protocol allows: 0 to 253 on v1,
  0 to 252 on v2, now given by `DynamixelProtocolHandler::max_id()`.
- `with_retries(retries, op)` on every controller runs a register access again, up to
  `retries` more times, while it fails on the bus: a timeout or a corrupted status packet.
  A bad name or value fails at once, and a motor answering with a fault is not retried,
  since the `_with_error` variants carry its error field. The Python by-name methods take
  it as a `retries=0` keyword, so a caller retrying a read no longer crosses back into
  Python between attempts.
- `sync_read_register` and its `_with_error` variant read a servo whose firmware has no
  Sync Read (the Feetech SCS series, `supports_sync_read` false) one id at a time, in the
  order asked, instead of sending an instruction that is never answered. The raw and
  typed sync reads still send Sync Read as asked.
- Register access by name for buses that mix servo definitions, or protocols (Reachy
  Mini has STS3215 on v1 and XL330 on v2 on one port). Each servo module has its
  definition as `DEFINITION`, a `ServoDefinition` value (name, protocol, `ServoInfo`,
  registers; `Hash`, so ids group by it), and the by-name access and `scan` are on it,
  taking the protocol handler and the port like the typed module functions; the
  definition checks that the handler speaks its protocol. The controllers' by-name
  methods now call their own `DEFINITION`, with no change to their API.
  `servo::definition::sync_read_register` / `sync_write_register` reach motors of several
  definitions sharing a protocol and the register's address and size in one instruction,
  each value laid out through its motor's definition. `bus::Bus` holds a port, a handler
  per protocol and the definition of each motor, and sends one instruction per such
  group, every group encoded before the first is sent. On Python: `Bus(serial_port, baudrate, timeout, {id: definition})` with the same
  methods as a controller's by-name ones, `retries` included, `scan(definition, ids=None)`,
  and the static `definition()` of each controller class. `RegisterError` gains `Layout`,
  `Protocol`, `UnknownMotor` and `ValueCount`, all found before anything is sent.

## Version 1.9.0

- Feetech STS3215: `maximum_acceleration` (address 85) is one byte, not two, and
  `acceleration_multiplier` is added at 86. The two-byte size was inherited from an early
  LeRobot table that marked the register as not in the memory table; Feetech's memory
  table has two one-byte registers there, so a two-byte write clobbered the multiplier.
- XL430: the baud rate register is now spelled `baud_rate`, as on the XL330; it was
  `buad_rate`. The generated `read_buad_rate` / `write_buad_rate` accessors and their sync
  variants are renamed accordingly, in Rust and Python.
- Python: expose each servo's control table. Every controller class gets two static
  methods, `registers()` and `register(name)`, so a register name can be resolved to its
  address and size from Python without opening a serial port. The Rust side already had
  `REGISTERS` and `register()`; the Python side was left to copy the table by hand. Entries
  are `RegisterInfo` values (`name`, `addr`, `size`, `access`) and `access` is a
  `RegisterAccess` enum (`Read`, `Write`, `ReadWrite`); both types are new in the module.

## Version 1.8.0

- Expose each servo's control table: every servo module now has `REGISTERS: &[RegisterInfo]`
  and `register(name)`, giving each register's name, address, size and access (read, write
  or read-write). Code that picks a register at runtime no longer has to hand maintain a
  name to accessor match. `RegisterInfo` is `#[non_exhaustive]`.
- Add the `indirect_addressing` example, which points a block of indirect address slots at
  scattered registers so they can be read as one contiguous block, and compares it against
  one read per register and one wide read spanning the gaps. Registers are named on the
  command line and resolved through `REGISTERS`.
- Fix the documentation generated for the per-register accessors: a register with a
  conversion documented only its raw accessor, one without rendered the literal
  placeholder `Read register $name (addr: $addr, ...)`, and raw and converted labels were
  swapped on several controller and Python methods.
- Python: add `close()` and `is_open()` on the controllers, so the serial port is released
  at a known point instead of whenever the object happens to be dropped. Methods called on
  a closed controller raise `RuntimeError`.
- Python: release the GIL for the duration of every serial transaction. Other Python
  threads now keep running while the bus is busy, instead of being blocked for the whole
  read or write. Covers the raw-address bindings and every generated per-register
  accessor (`read_*`, `sync_read_*`, `write_*`, `sync_write_*`), plus `ping`, `reboot`
  and `factory_reset`. The Python API is unchanged -- the generated `rustypot.pyi` is
  byte-identical.
- Document `sys.setswitchinterval` in the README: it caps how much GIL time a competing
  thread gets back, and its 5 ms default dominates a millisecond-scale bus transaction.
- Surface the status packet's error field, which was parsed and then dropped, so a caller
  can tell a healthy motor from one answering while it reports a fault. Adds
  `read_with_error`, `write_with_error` and `sync_read_with_error` on the protocol handler
  (sync read included, since a control loop polls there), the matching
  `read_raw_data_with_error`, `write_raw_data_with_error` and
  `sync_read_raw_data_with_error` on the controllers, and all three in Python.
  `read`/`write`/`sync_read` are untouched.
- Add `StatusError`, a newtype over that byte with the two protocol readings named:
  `v1_conditions()` decodes the v1 bitfield, while `v2_instruction_error()` and
  `v2_alert()` read the v2 layout, where bits 0-6 are an error *number* rather than
  flags. `DynamixelErrorV1` is now public. Python receives the raw byte, as the vendor
  SDKs do.
- Fix `with_post_delay` being ignored by `sync_read`, `fast_sync_read` and `sync_write`.
  The delay is documented as applying after each communication, but only `read`, `write`
  and `write_fb` ever slept it, so a control loop polling with `sync_read` -- the common
  case on hardware that needs the gap -- ran without one. Every transaction now sleeps
  it, including one that failed, which is when an immediate retry would otherwise close
  the gap; `write` and `write_with_error` previously skipped it on error and no longer
  do.

## Version 1.7.0

- Add fast sync read (protocol v2 instruction 0x8A): every motor appends its answer to a
  single status packet returned from the broadcast id, instead of each sending its own.
  Available as `DynamixelProtocolHandler::fast_sync_read`, or by enabling it once with
  `with_fast_sync_read()` so all `sync_read_*` methods use it. Requires firmware new
  enough to implement it (XL330: v46+); older firmware does not answer and the read
  times out.
- Add the `fast_sync_read_bench` example, which checks both instructions return the same
  data and times them side by side.
- Python: add `set_fast_sync_read()` on the protocol v2 controllers, which reroutes the
  existing `sync_read_*` methods.

## Version 1.6.0

- Handle Dynamixel protocol 2.0 byte stuffing: status packets whose data contains FF FF FD are now de-stuffed on reception (previously returned oversized params, breaking fixed-size reads e.g. when present current = -1), and instruction packet params are stuffed on transmission.
- Bump pyo3 to 0.29.0 and pyo3-stub-gen to 0.23.0 (fixes RUSTSEC-2026-0176, an out-of-bounds read in the PyList/PyTuple iterators).
- Track Cargo.lock in the repository.
- Add a memory soak test example.

## Version 1.5.0

- Add support for feetech Scs0043 motor.
- Pin pyo3 to 0.27.1 and pyo3-stub-gen to 0.21.0.

### Version 1.4.1

- Make flush method more robust and replace potential panic with error.

## Version 1.4.0

- Add support for factory reset in core library and python bindings.

## Version 1.3.0

- Add reboot support in core library.
- Add ping and reboot support in python bindings.

## Version 1.2.0

- Add support for AX motors (see https://github.com/pollen-robotics/rustypot/pull/93, thanks to @kacper-uminski)


## Version 1.1.0

- Add support for feetech Scs0009
- Add python type annotation 

## Version 1.0.0

- Cleanup APIs to offer two interfaces:
  - high-level interface (Controller) with a simple API for the most common use cases.
  - low-level interface (DynamixelProtocolHandler) for direct access to the protocol and fine-grained control of the bus ownership.
- Add Python bindings for the library (controller API).
- Add support for the feetech servo.
- Define register conversion at the macro level to simplify the code.

## Version 0.6.0

- Add dxl XL330 support

## Version 0.5.0

- Add an post delay option to the read and write method.
- Add dxl XM motor device

## Version 0.4.0

- Add support for orbita-2dof-foc device.

### Version 0.3.1

- Patch torque limit conversion.

## Version 0.3.0

- Add support for orbita-foc device.

## Version 0.2.0

- Add support for timeout in sync read v1

## Version 0.1.0

- Support protocol v1 and v2
- Support read, sync read, write, sync write, ping
- Support mx and xl-320
