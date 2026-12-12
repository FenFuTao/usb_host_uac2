# usb_host_uac2

> The code, the documentation and the tests of this component were written by
> an **AI coding agent**, working under human direction. What was verified, and what
> was not, is stated in [How this was built](#how-this-was-built).

> **Tested on the ESP32-S31 only.** The driver has been built and exercised on
> real hardware with an ESP32-S31, and on the host PC. **No other target has
> been tested**, and the component manifest declares no other target. A port to
> another chip is untested work, not a configuration change.

A USB Audio Class **host** driver for the ESP32-S31 dedicated USB-OTG port,
running on the ESP-IDF `usb_host` stack.

The component enumerates a **UAC 2.0** audio device, and a **UAC 1.0** device as
well, identifies its model from the class-specific descriptor tree, negotiates
the sampling frequency the device actually supports, and then transports digital
audio over an isochronous endpoint in both directions.

Both releases are normalized into one device model (see
[UAC 1.0 support](#uac-10-support)), so the API below is identical for a 1.0 and
a 2.0 device.

| Requirement | How it is met |
| --- | --- |
| Identify the attached device | Full AudioControl entity walk: terminals, units, clock domain, AudioStreaming alternate settings, string descriptors |
| Negotiate the usable rate | Reads Clock Source `SAM_FREQ_CONTROL` in `RANGE` form, intersects it with the caller's request and writes `CUR` |
| Send digital audio | Isochronous OUT engine with per-period pacing and explicit feedback support |
| Low RAM | Zero-copy: the application samples are written straight into DMA transfer buffers, no ring buffer |
| Low CPU | One pacing step per service period, no floating point, no per-sample work in the driver |

---

## How this was built

The code, the documentation and the tests of this component were written by an
**AI coding agent**, working under human direction. The result was verified
rather than assumed, and this is what was verified:

* **1711 assertions in a native host test suite**, all passing: 194 UAC 2.0
  descriptor checks, 112 UAC 1.0 descriptor checks, 1205 pacing checks, 101
  control request checks and 99 device report checks;
* **two target builds on ESP-IDF v6.1.1 for the ESP32-S31**, with no compiler
  warning. The ESP32-S31 is the only target that has been built or tested at
  all;
* **board sessions on an ESP32-S31 with a UAC 2.0 device**: the audit firmware
  calls every public function of the header and checks the volume path against
  the device (12 checks, 11 passed, 0 failed, 1 skipped - the skipped one is a
  mute control that the device answers with a STALL), and the delivery
  firmware runs for minutes with 0 transfer errors, 0 underruns and 0 empty
  service periods at 99.80 % to 100.15 % of the nominal rate on playback and
  99.80 % to 100.00 % on capture.

That is an empirical record, not a formal verification and not a certification.
No review of the driver by a human expert is claimed.

---

## Scope

This is a **complete low-level component**. It implements the parts of the USB
Audio Class specifications that a host needs to drive an audio function, so
that it can serve as the bottom layer of a product without being patched up
first. The parts that a particular product does not need are removed at
integration time through the Kconfig options, not by leaving them out of the
driver.

| Area | What is implemented |
| --- | --- |
| Discovery | Enumeration, full configuration descriptor parsing, the AudioControl entity tree, string descriptors, the device report |
| Class releases | UAC 2.0 and UAC 1.0, normalized into one device model |
| Rate | Clock Source `RANGE`/`CUR`, clock validity, the 1.0 endpoint rate control, read-back and clamping, the `tSamFreq[]` fallback |
| Formats | Type I PCM, PCM8, IEEE float, A-law, mu-law; per alternate setting; bandwidth check; enumeration of the settings an interface offers |
| Streaming | Playback and capture, zero copy, exact pacing, explicit feedback, detection of implicit feedback |
| Controls | Feature Unit mute and volume on the master channel and on every channel, the volume range, the valid alternate settings, the endpoint pitch control |
| Robustness | Retries after bus events, STALL and timeout handling, a parked transfer after an unanswered request, the state of the control channel, disconnect handling, suspend and resume, per channel data compaction |
| Hot plug | The session of the device: what happened on an attach or a detach, the flags of the last event, a gate that keeps a device from making noise |
| Statistics | The counters of a stream: errors, underruns, skipped transfers, the feedback deviation in ppm, the periods scheduled, empty and missed, the frames that crossed the bus |

The capabilities that are **not** implemented are listed under
[Limitations](#limitations); they are named there rather than left to be
discovered.

## Requirements

* ESP-IDF **v6.1** or newer (the component is built and verified on **v6.1.1**)
* `espressif/usb` **1.6.1** or newer (the component asks for `^1.6.1`); it
  carries the `usb_host` stack, so it is pulled in automatically
* The **ESP32-S31**, the only target with a High-Speed capable OTG peripheral
  that this component supports today
* A UAC 2.0 or UAC 1.0 device. A 1.0 function is driven through its endpoint
  sampling frequency control; see [UAC 1.0 support](#uac-10-support)

The component is verified on the **ESP32-S31** only, and that is the only
target the manifest declares. Other OTG capable targets are not exercised, so
they are not offered.

The ESP32-S31 exposes a single USB-OTG controller connected to the internal
UTMI PHY (`USB_DWC_LL_GET_HW(0) == &USB_OTGHS`), so no external transceiver is
needed for High Speed operation.

The component is bound to no board: every ESP32-S31 carries that same single
USB-OTG controller and PHY, and the driver drives no GPIO, no pin assignment and
no board specific power control. It runs on any ESP32-S31 design that routes the
OTG port to a connector and powers VBUS.

### Reference board notes

The notes below describe the board the component was verified on; they are not
requirements of the component. On the rev11 carrier board the driver is used on
the **J2** OTG port; **J1** is the USB-Serial-JTAG console and download port
(the COM number is assigned by the host). Two facts about that board constrain
the driver setup:

* the OTG 5 V is **permanently on** - `U4.EN` is hard-wired to 5 V and there is
  no VBUS control GPIO - so `usb_host_config_t.root_port_unpowered` must stay
  `false`, and a hung device can only be power-cycled by unplugging it;
* the port is High Speed (480 Mbps), so the isochronous service period follows
  `8000 / 2^(bInterval-1)`.

The pin allocation of that board is a property of the board and not of the
component: the driver drives no GPIO, no pin and no board level power control,
so an integrator only has to route the OTG port to a connector and power VBUS.
The console pins and the strapping pins of that board belong to the board as
well and are of no concern to the driver.

The USB Host stack is a dependency of the component and is pulled in
automatically:

```yaml
# idf_component.yml
dependencies:
  espressif/usb: "^1.6.1"
```

## Adding the component

The component is published as a GitHub repository, and a release workflow
uploads it to the ESP Component Registry. Until the registry copy is
available, the GitHub dependency is the way to consume it.

### Directly from the GitHub repository

```yaml
# idf_component.yml
dependencies:
  FenFuTao/usb_host_uac2:
    git: https://github.com/FenFuTao/usb_host_uac2.git
```

### From the ESP Component Registry

```bash
idf.py add-dependency "FenFuTao/usb_host_uac2^1.0.0"
```

The component manager writes the dependency into the `idf_component.yml` of
your own component.

### As a local copy

```cmake
# CMakeLists.txt
set(EXTRA_COMPONENT_DIRS components)
```

Then list it as a dependency of your component or `main`:

```cmake
idf_component_register(SRCS "app.c"
                       REQUIRES usb_host_uac2)
```

## Quick start

Only one task may call `uac2_host_handle_events()`. Everything the driver needs
to do on behalf of the `usb_host` stack happens there or in the transfer
completion callbacks.

The application callback runs on the driver's own dispatch task, never inside
`usb_host_client_handle_events()`. That is what makes it safe to negotiate a
rate, open a stream or issue any other class request directly from
`UAC2_HOST_EVENT_DEVICE_CONNECTED`: the library delivers the completion of a
control transfer only while it is handling client events, so a callback that
blocked on one from inside that loop would deadlock until the request timed out.

```c
#include "usb/usb_host.h"
#include "usb/uac2_host.h"

static void uac2_event_cb(uac2_dev_handle_t dev, uac2_host_event_t event,
                          uint8_t addr, int reason, void *arg)
{
    switch (event) {
    case UAC2_HOST_EVENT_DEVICE_CONNECTED:
        /* The model has already been parsed at this point. */
        uac2_host_printf_device_info(dev);
        break;
    case UAC2_HOST_EVENT_DEVICE_RECONNECTED:
        /* The same device as before. What happens now is the decision of
         * the application: resume the playback, keep it paused or block it. */
        break;
    case UAC2_HOST_EVENT_DEVICE_UNSUPPORTED:
        ESP_LOGW(TAG, "audio device at %u is unusable, reason %d", addr, reason);
        break;
    case UAC2_HOST_EVENT_DEVICE_DISCONNECTED:
        /* Close every stream here: the device is only freed - and the root
         * port only recycled - once the last client reference is gone. */
        break;
    case UAC2_HOST_EVENT_DEVICE_SUSPENDED:
    case UAC2_HOST_EVENT_DEVICE_RESUMED:
        /* The driver parks and restarts the streams on its own; the
         * application only has to keep its handles. */
        break;
    }
}

void app_main(void)
{
    const usb_host_config_t host_cfg = {
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_cfg));

    const uac2_host_config_t cfg = {
        .create_background_task = false,   /* this example pumps events itself */
        .callback               = uac2_event_cb,
        .callback_arg           = NULL,
    };
    ESP_ERROR_CHECK(uac2_host_install(&cfg));

    while (true) {
        uac2_host_handle_events(portMAX_DELAY);
    }
}
```

Set `create_background_task` to `true` to have the driver spawn its own event
task instead. The `usb_host` library task must also be running: the snippet
above is the whole driver setup, and everything the driver does on behalf of
the stack happens in `uac2_host_handle_events()` or in the transfer completion
callbacks.

The USB Host library of `espressif/usb` 1.5.0 and 1.6.1 has **no shared event
handling path**: every client pumps its own events, so `uac2_host_handle_events()` is the
only way to pump them. The driver keeps a compile time guard for a future library that
adds one, but no released version provides it.

### Hot plug: what happened and what may happen next

A device that is unplugged and plugged in again is **not** the same object as
before: the driver closes the removed device and the stack hands out a new
address for the new one. The application has to learn from the driver what
happened, and it has to decide what to do next. That decision belongs to the
application, not to the driver.

The driver reports it in two places:

* the event tells the application **that** something happened -
  `UAC2_HOST_EVENT_DEVICE_RECONNECTED` is delivered for a device that was seen
  before, instead of `UAC2_HOST_EVENT_DEVICE_CONNECTED`;
* the session tells the application **what** happened -
  `uac2_host_get_session_info()` returns the flags of the last event.

```c
static void uac2_event_cb(uac2_dev_handle_t dev, uac2_host_event_t event,
                          uint8_t addr, int reason, void *arg)
{
    uac2_session_info_t session;
    if (uac2_host_get_session_info(&session) != ESP_OK) {
        return;
    }

    switch (event) {
    case UAC2_HOST_EVENT_DEVICE_CONNECTED:
        /* First time: the device was never seen before. */
        break;
    case UAC2_HOST_EVENT_DEVICE_RECONNECTED:
        if (session.flags & UAC2_SESSION_FLAG_STREAMING) {
            /* It was playing when it went away: the application may resume
             * it, may keep it paused or may not allow it at all. */
        }
        break;
    case UAC2_HOST_EVENT_DEVICE_DISCONNECTED:
        /* The device is gone. The application decides what the next attach
         * may do, and the driver keeps the flags of this event. */
        break;
    default:
        break;
    }
}
```

| Flag | What it says |
| --- | --- |
| `UAC2_SESSION_FLAG_FIRST_ATTACH` | The device was seen for the first time |
| `UAC2_SESSION_FLAG_RECONNECTED` | The device was seen before and came back |
| `UAC2_SESSION_FLAG_DEVICE_REPLACED` | Another device took the place of the previous one |
| `UAC2_SESSION_FLAG_PLAYBACK_BLOCKED` | The playback was blocked when the event was raised |
| `UAC2_SESSION_FLAG_STREAMING` | A stream was running when the event was raised |

The device is recognized by its port, its vendor and product id and its serial
number. A device without a serial number can only be told apart from another
one by its ids, so swapping two identical devices is reported as a reconnect.

### Keeping a device from making noise

An application that does not want a device to make noise can say so, and the
driver enforces it: while the playback is blocked, a playback stream is not
opened and not started.

```c
uac2_host_set_playback_allowed(false);   /* the device stays silent */
/* ... */
uac2_host_set_playback_allowed(true);    /* the application allows it again */
```

The gate belongs to the driver and covers every device of the driver. The
capture streams are not affected: the gate is about the playback only. The
driver never blocks the playback on its own, the application decides.

### Closing the device and removing the driver

A device that is unplugged is closed by the driver itself. A device that stays
attached has to be closed by the application, because the driver holds it for
as long as it is plugged in:

```c
/* Every stream of the device first: the USB Host library refuses to close a
 * device whose interface is still claimed. */
uac2_stream_close(tx);
uac2_stream_close(rx);

/* Then the device, and only then the driver. */
ESP_ERROR_CHECK(uac2_host_close_device(dev));
ESP_ERROR_CHECK(uac2_host_uninstall());
```

The event pump of the application has to stand down before the driver is
removed: the USB Host library refuses to deregister a client that is handling
events at that moment (`usb_host_client_deregister()` in `usb_host.c` checks
`handling_events`). When the driver runs its own event task,
`uac2_host_uninstall()` takes care of that on its own.

`uac2_host_close_device()` reports `ESP_ERR_INVALID_STATE` when the device
still has open streams, and when its control channel is blocked: the stack
has no way to abort a transfer on the default endpoint, so it still owns the
transfer the device did not answer, and it asserts that no control transfer
is in flight when a device is closed. Such a device has to be unplugged.

### Printing the model

`uac2_host_printf_device_info()` emits a report built entirely from the parsed
descriptors. The text is produced by a pure module, so it is covered by the
native test suite rather than only observed on a console:

```
==================== UAC 2.0 device ====================
  Model       : Example Audio USB Audio 2.0 Speaker
  Serial      : 0001
  VID:PID     : 1D6B:0104 (bcdDevice 0100, bcdUSB 0200)
  USB address : 2, port 1
  Speed       : Full Speed
  Audio class : bcdADC 0200, category Speaker
  AC interface: 0, 1 AudioStreaming interface(s)
  ---- Interface 1: PLAYBACK, terminal Speaker (0x0301) ----
       Feature Unit 3 (mute rw, volume rw)
       alt 1: 2 ch x 16 bit (2 byte subslot), EP 0x01 mps 196, interval 1, asynchronous, feedback EP
              formats 0x00000001, clock source 40, rates 44100..96000 Hz (3 discrete)
========================================================
```

### Listing the formats of an interface

Before opening a stream it is worth knowing what the device offers:

```c
uac2_alt_info_t alts[8];
uint8_t count = 0;
ESP_ERROR_CHECK(uac2_host_get_alt_settings(dev, index, alts, 8, &count));
for (uint8_t i = 0; i < count; i++) {
    printf("alt %u: %u ch x %u bit @ %" PRIu32 " Hz\n", alts[i].alt,
           alts[i].channels, alts[i].bit_resolution, alts[i].rate_max);
}
```

Only the settings the parser accepted are listed, so every entry can be
opened. A setting whose `bmFormats` holds no linear format is not among them:
the driver writes PCM samples and would put noise on the wire.

### Negotiating the rate

```c
uac2_rate_request_t req = {
    .preferred_rate = 48000,
    .min_rate       = 44100,
    .max_rate       = 96000,
    .exact_only     = false,
};
uac2_rate_result_t result;
ESP_ERROR_CHECK(uac2_host_negotiate_rate(dev, ac_iface, &req, &result));
ESP_LOGI(TAG, "using %" PRIu32 " Hz (asked for %" PRIu32 ", clamped %d)",
         result.rate, result.requested_rate, result.clamped);
```

The negotiation, in order:

1. Reads the Clock Source's `RANGE` sub-ranges (`uac2_host_get_clock_info()`).
2. Picks the candidate closest to `preferred_rate`, honouring `min_rate`,
   `max_rate` and `exact_only`, snapping to `res` on continuous ranges.
3. Writes `CUR` and reads it back — a device is free to clamp, and only the
   value it reports is trusted.
4. When the Clock Source exposes no `RANGE` (common on firmware that only
   implements `GET`/`SET CUR`), validates and clamps the request against the
   `tSamFreq[]` frequencies the AudioStreaming format descriptors declare
   instead of accepting it blindly.
5. Reads back Clock Validity when the device implements it.

A stream that is already running blocks negotiation with
`ESP_ERR_INVALID_STATE`, because the valid alternate settings depend on the
clock (audio20.pdf 3.16.3).

### Streaming audio

Playback, zero copy:

```c
uac2_buffer_t buf;
if (uac2_stream_tx_acquire(stream, &buf, pdMS_TO_TICKS(100)) == ESP_OK) {
    uint32_t frames = buf.capacity / frame_size;
    render_audio(buf.data, frames);              /* write straight into DMA memory */
    ESP_ERROR_CHECK(uac2_stream_tx_commit(stream, &buf, frames));
}
```

`uac2_stream_tx_acquire()` blocks until the driver owns a free transfer buffer.
There is no intermediate copy: the bytes the application writes are the bytes
that go on the wire.

Capture is symmetric with `uac2_stream_rx_acquire()` /
`uac2_stream_rx_release()`. For code that cannot work in-place,
`uac2_stream_write()` and `uac2_stream_read()` add a copy for convenience.

### Opening a stream

`uac2_stream_open()` clears the handle it is given **before** it opens
anything, so a refused open leaves the caller with no handle at all. The
handle of a stream that is already running therefore has to live in a
different variable than the one the open writes into:

```c
/* s_stream holds the running stream */
uac2_stream_handle_t play = NULL;
if (uac2_stream_open(dev, &cfg, &play) != ESP_OK) {
    /* play is NULL, s_stream is untouched and still running */
    return;
}
s_stream = play;
```

Handing the running handle to the open call is a silent way to stop the
playback: the open is refused, the handle is gone, and the task that owns
the stream writes to a `NULL` handle and leaves. It is also why an
application should not start a stream that is already open - the driver
refuses the second stream, which is the right answer, but the refusal
alone does not keep the first one alive.

### Feature Unit controls

```c
uac2_host_set_mute(stream, true);
uac2_host_set_volume_db(stream, -6);      /* rounded to the device resolution */
uac2_host_get_volume_range(stream, &min_db, &max_db, &res_db);
```

Volume is addressed in 1/256 dB internally, which is what the Feature Unit
reports, so no precision is lost in either direction.

A Feature Unit carries one control bitmap per channel and the **master channel
is optional**: many devices expose mute and volume on the channels only. The
functions above then address every channel that carries the control, so that
"set the volume" means the whole stream. The `_ch` variants address one named
channel, where 0 is the master channel:

```c
uac2_host_set_volume_db_ch(stream, 1, -6);   /* first audio channel */
uac2_host_get_volume_db_ch(stream, 1, &db);
uac2_host_set_mute_ch(stream, 2, true);
```

---

### Optional class controls

Three controls are optional and a device may or may not implement them:

```c
uint64_t valid_alts = 0;
uac2_host_get_valid_alt_settings(stream, &valid_alts);

bool pitch = false;
uac2_host_get_ep_pitch(stream, &pitch);

int16_t min_db, max_db, res_db;
uac2_host_get_volume_range_ch(stream, 1, &min_db, &max_db, &res_db);
```

A device that answers with a STALL reports `ESP_ERR_NOT_SUPPORTED`, which is
a fact about the device and not a failure of the driver. A device that does
not answer at all is harder: the USB Host library cannot abort a transfer on
the default endpoint, so that request blocks the control channel. The driver
parks the transfer, waits once in a bounded way for the library to retire it,
and reports the channel as blocked afterwards:

```c
if (uac2_host_get_ctrl_channel_state(dev) != UAC2_CTRL_CHANNEL_OK) {
    /* The controls are gone, the streams keep running. */
}
```

The audio streams do not use the control channel, so a blocked channel costs
the application its controls, not its audio.

## The interface

The public interface is one header, `usb/uac2_host.h`, and the functions below
are all of it.

### Host and session

| Function | What it does |
| --- | --- |
| `uac2_host_install()` | Install the driver; call it after `usb_host_install()` |
| `uac2_host_uninstall()` | Remove the driver; every stream and device has to be closed first |
| `uac2_host_handle_events()` | Pump the USB Host client events; needed without a driver task |
| `uac2_host_get_session_info()` | Describe the session of the device: state, flags, counters |
| `uac2_host_set_playback_allowed()` | Allow or block the playback of every device of the driver |
| `uac2_host_get_playback_allowed()` | Whether the playback is allowed right now |

### Device information and report

| Function | What it does |
| --- | --- |
| `uac2_host_get_device_info()` | Identity and topology of a device: ids, speed, strings |
| `uac2_host_printf_device_info()` | Print the parsed model, the entity tree and the formats |
| `uac2_host_get_stream_count()` | Number of AudioStreaming interfaces of a device |
| `uac2_host_get_stream_info()` | Describe one AudioStreaming interface: direction, terminal |
| `uac2_host_get_alt_info()` | Describe one alternate setting of an interface |
| `uac2_host_get_alt_settings()` | List the usable alternate settings of an interface |
| `uac2_host_find_stream()` | Index of the interface that has a given direction |
| `uac2_host_close_device()` | Close a device that stays attached |

### Rate negotiation

| Function | What it does |
| --- | --- |
| `uac2_host_get_clock_info()` | Read the frequency capabilities of the clock of an interface |
| `uac2_host_get_rate()` | Read the sampling frequency the clock of an interface runs at |
| `uac2_host_negotiate_rate()` | Negotiate a rate: pick it, program it and read it back |

### Controls

| Function | What it does |
| --- | --- |
| `uac2_host_get_ctrl_channel_state()` | Whether the control channel of a device is still usable |
| `uac2_host_set_mute()` | Set the mute of the Feature Unit of a stream |
| `uac2_host_get_mute()` | Read the mute of the Feature Unit of a stream |
| `uac2_host_set_mute_ch()` | Set the mute of one Feature Unit channel, 0 is the master channel |
| `uac2_host_get_mute_ch()` | Read the mute of one Feature Unit channel |
| `uac2_host_set_volume_db()` | Set the volume of the Feature Unit of a stream, in 1/256 dB |
| `uac2_host_get_volume_db()` | Read the volume of the Feature Unit of a stream, in 1/256 dB |
| `uac2_host_set_volume_db_ch()` | Set the volume of one Feature Unit channel, in 1/256 dB |
| `uac2_host_get_volume_db_ch()` | Read the volume of one Feature Unit channel, in 1/256 dB |
| `uac2_host_get_volume_range()` | Volume range of the master channel of a stream |
| `uac2_host_get_volume_range_ch()` | Volume range of one Feature Unit channel |
| `uac2_host_set_volume()` | Set the master volume as a 0..100 percentage of its range |
| `uac2_host_get_volume()` | Read the master volume as a 0..100 percentage of its range |
| `uac2_host_get_valid_alt_settings()` | Read the alternate settings the device reports as valid |
| `uac2_host_get_ep_pitch()` | Read the pitch control state of the data endpoint |

The last two are optional controls: a device that does not implement them
answers with an error, which is a fact about the device and not a failure of
the driver.

### Streams

| Function | What it does |
| --- | --- |
| `uac2_stream_open()` | Open an AudioStreaming interface and prepare it for streaming |
| `uac2_stream_close()` | Stop a stream and release its resources |
| `uac2_stream_start()` | Start the transfers of a stopped stream |
| `uac2_stream_stop()` | Stop the transfers and put the interface back to alternate setting 0 |
| `uac2_stream_get_params()` | Parameters of a running stream |
| `uac2_stream_tx_acquire()` | Take the next free transmit buffer, in the DMA memory |
| `uac2_stream_tx_commit()` | Submit a transmit buffer that the application filled |
| `uac2_stream_tx_space()` | Frames that can be queued without blocking |
| `uac2_stream_write()` | Copy based transmit helper |
| `uac2_stream_rx_acquire()` | Take a buffer that holds received audio |
| `uac2_stream_rx_release()` | Hand a received buffer back to the driver |
| `uac2_stream_read()` | Copy based receive helper |

### Statistics

| Function | What it does |
| --- | --- |
| `uac2_stream_get_stats()` | Counters of a stream: errors, underruns, periods, frames, feedback |
| `uac2_stream_reset_stats()` | Reset the counters of a stream |

### Names for log lines

| Function | What it does |
| --- | --- |
| `uac2_speed_to_str()` | Name of a USB speed |
| `uac2_stream_event_to_str()` | Name of a stream event |
| `uac2_terminal_type_to_str()` | Name of a terminal type |
| `uac2_category_to_str()` | Name of an audio function category |
| `uac2_session_state_to_str()` | Name of a session state |
| `uac2_session_flags_to_str()` | Names of a set of session flags, separated by commas |

## Trade-offs and design decisions

These are the choices an integrator has to live with, and what each of them
costs. They are decisions, not defects.

* **Zero copy.** The application fills the DMA transfer buffer itself, so the
  bytes it writes are the bytes that go on the wire. The price is a deadline:
  the application has to meet one per service period, and a missed one is
  silent - the controller reports the missing period as an empty transfer.
* **The driver has no clock of its own.** The playback rate is "submissions per
  second x frames per submission" and the capture rate is the rate at which
  the application hands the buffers back. A slow application therefore
  produces a slow clock, and no error is reported: only the rate measured
  from the outside shows it.
* **The buffer is sized by time, not by packet count.** The number of service
  periods per transfer is derived from the endpoint interval and from the
  service period rate, so a High Speed endpoint and a Full Speed one end up
  with the same latency. The price is that the packet count of a transfer
  depends on the endpoint, and an endpoint whose interval does not fit the
  controller's periodic transfer list is refused.
* **Integer only pacing.** The driver uses no floating point and does no work
  per sample; the fraction of a frame that a composite stream owes is carried
  by an exact integer accumulator. The price is that the driver moves the
  bytes it is given: it does not resample and it does not convert the format,
  so the application has to produce the samples the device expects.
* **An unanswered control request parks the transfer.** The USB Host library
  cannot abort a transfer on the default endpoint, so the driver keeps that
  transfer, waits once in a bounded way and then declares the control channel
  blocked: every later request fails immediately with
  `ESP_ERR_INVALID_STATE`. The audio streams do not use the control channel,
  so they are not affected. The price is the controls of that device until it
  is re-enumerated.
* **A STALL and a silence are told apart, on purpose.** A device that STALLs
  a request keeps its control channel, because the pipe is reset and the next
  request works. A device that does not answer does not, because the stack
  still owns that transfer. That difference is the reason for the parked
  transfer and for `uac2_host_get_ctrl_channel_state()`.
* **UAC 1.0 is driven through the endpoint.** A 1.0 function has no Clock
  Source entity: `clock_id` stays 0, the rate is programmed with the endpoint
  sampling frequency control, and the frequencies the format descriptor
  declares serve as the envelope of that range rather than as a list to choose
  from.
* **One alternate setting per stream.** Only one alternate setting of a stream
  is active at a time, as the specification requires, so switching the rate
  re-opens the stream.
* **No board, no GPIO.** The component is bound to no board: it drives no GPIO,
  no pin and no board level power control. The port power belongs to the
  application and to the `usb_host` configuration.

---

## Architecture

```
                    +-------------- uac2_host.c ---------------+
   usb_host --------| install / enumeration / rate negotiation |
                    +------+-----------------------+-----------+
                           |                       |
                   +-------v--------+      +-------v---------+
                   | uac2_desc.c    |      | uac2_ctrl.c     |
                   | uac2_desc_v1.c |      | class requests  |
                   | pure parsers   |      +-------+---------+
                   +-------+--------+              |
                           |               +-------v---------+
                   +-------v--------+      | uac2_stream.c   |
                   | uac2_pacing.c  |      | isochronous I/O |
                   | pure pacing    |      +-----------------+
                   +----------------+
```

`uac2_desc.c`, `uac2_desc_v1.c` and `uac2_pacing.c` are deliberately **free of
any ESP-IDF or hardware dependency**. They hold the logic that is easy to get
wrong — the descriptor tree walk, the 1.0 to 2.0 normalization and the packet
pacing — and they are compiled and executed on the host PC by the native test
suite described under [Testing](#testing).

### Descriptor parsing

Every descriptor field is read through `uac2_le16()` / `uac2_le32()` at an
explicit byte offset, never through a `__attribute__((packed))` struct. Two
reasons:

* unaligned multi-byte accesses trap on RISC-V, and descriptor buffers are not
  aligned;
* the length of a class-specific descriptor varies with its content (the
  number of channels, sub-ranges and clock associations), so a fixed struct
  cannot describe it anyway.

Each descriptor is validated against a minimum length before any field is read,
and every walk is hop-limited, so a malformed or hostile descriptor cannot cause
an out-of-bounds read or an infinite loop. The host tests feed every possible
truncation of every test descriptor through the parser to prove this.

### Isochronous engine

A transfer carries `UAC2_PACKETS_PER_URB` service periods, and `UAC2_NUM_URBS`
transfers are kept in flight. With the default `UAC2_PACKETS_PER_URB = 0` that
number is derived from `UAC2_BUFFER_MS` and the endpoint's service period rate,
so the driver commits a fixed *time* of audio to the bus rather than a fixed
number of packets: a High Speed endpoint at 8000 periods per second and a Full
Speed one at 1000 periods per second end up with the same latency.

The number of packets in one transfer is bounded by the controller as well:
it builds one descriptor per packet *and* per endpoint interval, and its
periodic transfer list holds 64 slots of which three are reserved for
scheduling margin, so one transfer may cover at most 61 packet-and-interval
combinations. The driver therefore caps a transfer at 61 divided by
2^(bInterval - 1) packets, and refuses an endpoint whose interval does not fit
the list at all. The packet
sizes inside a transfer follow
`frmts20.pdf` §2.3.1.1: alternate between `floor(rate·period)` and
`ceil(rate·period)` frames using an exact fractional accumulator, so 44.1 kHz
composites stay exact over the long term instead of accumulating drift.

For an asynchronous endpoint with explicit feedback, the reported rate replaces
the nominal one and the same accumulator produces the new pattern. Devices that
ship the feedback value in the wrong format family are detected automatically:
the value is decoded per its declared byte count (10.14 in three bytes at Full
Speed, 16.16 in four bytes at High Speed) and then, if the result is not within
12.5% of the nominal rate, the shift that brings it closest to nominal is
applied. Adjacent shifts differ by a factor of two, so the choice is
unambiguous, and a value that no shift can explain is rejected rather than used.

---

## UAC 1.0 support

A UAC 1.0 function is described with a completely different set of descriptors,
so supporting it does not mean reusing the 2.0 parser with a flag. It is a
second parser, `uac2_desc_v1.c`, that normalizes a 1.0 function into the same
`uac2_device_model_t`. Everything above it - the device report, rate
negotiation, alternate setting selection, the streaming engine - is written once
and does not know which release it is talking to.

The differences that matter, and how each is handled:

| UAC 1.0 | Normalization |
| --- | --- |
| No clock entities at all | `clock_id` stays 0; the rate belongs to the endpoint |
| Rate is `CS_EP_GENERAL.bmAttributes` bit 0 plus a 3-byte endpoint request | `freq_ctrl_supported` records it, `uac2_ctrl_v1_set_ep_rate()` drives it |
| Feature Unit has `bControlSize`, one bit per control | Each set bit becomes a `0b11` read/write pair of the 2.0 encoding |
| `wFormatTag` instead of `bmFormats` | `0x0001` becomes `UAC2_TYPE_I_PCM`, so the "is this linear PCM" check is unchanged |
| Type I format carries `bNrChannels` and `bSubframeSize` | Read at the 1.0 offsets; `bSubslotSize` is the same field |
| No audio function category, no clock validity | Reported as category 0 and `clock_valid = true` |

Which parser runs is decided by `bcdADC` in the AudioControl header descriptor
(`0x0100` or `0x0200`), because the descriptor layout is what has to be parsed.
`bInterfaceProtocol` is only a tiebreaker: devices exist that report one release
there and carry the other in the chain.

Rate negotiation on a 1.0 device asks the endpoint for its own limits
(`GET_MIN` / `GET_MAX` / `GET_RES`) before falling back to the frequencies the
format descriptors declare. A discrete list is treated as its envelope in that
fallback, and the read-back after `SET_CUR` catches whatever is left, so an
unsupported value can never be reported as accepted.

Two further 1.0 quirks are handled:

* the endpoint-recipient request is first sent with `wIndex = (iface << 8) | ep`
  as the specification says, and retried with the bare endpoint address, which
  is what some vendor firmware and the espressif UAC 1.0 driver assume;
* the class-specific endpoint descriptor is applied whether it appears before
  or after the standard endpoint descriptor, which is a documented deviation
  (Jabra Link and others).

Disable it with `CONFIG_UAC2_DISABLE_UAC1` when only 2.0 devices matter: it
removes the parser entirely and saves about 4.4 KB of image.

## Configuration

All options are under `Component config → USB Host UAC 2.0`.

| Option | Default | Effect |
| --- | --- | --- |
| `UAC2_MAX_STREAMS` | 4 | AudioStreaming interfaces modelled per device |
| `UAC2_MAX_ALTS` | 6 | Alternate settings stored per interface |
| `UAC2_MAX_ENTITIES` | 24 | AudioControl entities stored per device |
| `UAC2_MAX_RATE_RANGES` | 8 | `RANGE` sub-ranges stored per clock source |
| `UAC2_NUM_URBS` | 4 | Isochronous transfers in flight |
| `UAC2_BUFFER_MS` | 5 | Target buffering time; the service periods per transfer are derived from it |
| `UAC2_PACKETS_PER_URB` | 0 | Service periods per transfer; 0 derives them from `UAC2_BUFFER_MS` |
| `UAC2_CTRL_TIMEOUT_MS` | 500 | Class request timeout |
| `UAC2_CTRL_RECOVER_WAIT_MS` | 1000 | Wait for an unanswered request to be retired before the control channel is reported as blocked |
| `UAC2_CTRL_RETRIES` | 3 | Attempts for a request that fails after a bus event |
| `UAC2_DISABLE_UAC1` | n | Drop the UAC 1.0 parser from the image |
| `UAC2_PRINTF_DEVICE_ON_CONNECT` | y | Print the model automatically on attach |

### Trimming the component

The driver ships complete; the product decides what it needs. These options
reduce the footprint without touching the public interface:

| Option | What it removes | What it costs |
| --- | --- | --- |
| `CONFIG_UAC2_DISABLE_UAC1` | the UAC 1.0 parser and its control path | about 4.4 KB; a 1.0 device is then reported as unsupported |
| `CONFIG_UAC2_PRINTF_DEVICE_ON_CONNECT` | the automatic device report on attach | the report is still available on demand |
| `CONFIG_UAC2_MAX_STREAMS`, `CONFIG_UAC2_MAX_ALTS`, `CONFIG_UAC2_MAX_ENTITIES`, `CONFIG_UAC2_MAX_RATE_RANGES` | the storage for models bigger than the product needs | per device RAM; devices with more are truncated, and the truncation is reported |
| `CONFIG_UAC2_NUM_URBS`, `CONFIG_UAC2_BUFFER_MS`, `CONFIG_UAC2_PACKETS_PER_URB` | transfer buffers | DMA memory and scheduling jitter tolerance |

Nothing else is optional: the class request builders, the pacing arithmetic,
the feedback decoder and the rate negotiation are the component itself.

### Which core it runs on

`uac2_host_config_t.core_id` decides where the driver runs its own tasks
(`tskNO_AFFINITY` by default, which lets the scheduler decide). On a
dual core target the whole audio pipeline can be pinned to one core - the
driver's dispatch task, its worker task, the application's tasks and the USB
host event pump - so that the other core keeps its performance for whatever
the product runs beside the audio.

The price is measurable and it is worth measuring: with the event pump and
the application on the same core, an application that reads its samples out
of the flash takes that core away from the pump. On the ESP32-S31 the
playback rate fell from 9557 to 9427 transfers per 5 s when the pipeline was
pinned to one core, because the flash reader and the event pump then share
it. The flash read itself is not the problem any more - see
[the limitations](#limitations) - but the sharing of the core still is.

### Memory

Per device, the descriptor model costs roughly

```
UAC2_MAX_ENTITIES × 24 B  +  UAC2_MAX_STREAMS × (32 + UAC2_MAX_ALTS × 44) B
```

which is **1700 bytes** with the defaults —
allocated once at attach and freed at detach. Streaming memory is
`UAC2_NUM_URBS × periods per transfer × bytes per period` per stream, and every
byte of it is a buffer the application writes into directly. With
`UAC2_BUFFER_MS = 10` on a High Speed endpoint that is 4 × 20 periods. On the
reference device (48 kHz stereo 16 bit, 8000 service periods per second) the byte
budget of one service period is 56 bytes - twice the 24 bytes the nominal frame
count needs, so a device that runs up to twice the nominal rate still fits -
and the buffer is 4 × 20 × 56 = 4480 bytes per playback stream. The capture side
uses the endpoint maximum instead (96 bytes), so it comes to 4 × 20 × 96 =
7680 bytes per stream. This is the price of absorbing a 4.7 ms flash read
without losing a service period.

`UAC2_PACKETS_PER_URB` is bounded at 61 by the DWC host controller, whose
periodic list has 64 slots with 3 reserved for scheduling margin.

---

## Testing

Without a board, the driver is validated two ways.

### Native unit tests

The pure modules of the component — `uac2_desc.c`, `uac2_desc_v1.c`,
`uac2_pacing.c`, `uac2_req.c` and `uac2_report.c` — are compiled on the host PC
with any C11 compiler and run against shims of the ESP-IDF types, so no
ESP-IDF installation is required. The suites build real UAC 2.0 descriptor blobs
byte by byte and check the parser against them; they also cover every
truncation of every blob, the pacing pattern against the worked example in the
specification, feedback format detection and rate selection.

Current state: **194 UAC 2.0 descriptor checks, 112 UAC 1.0 descriptor checks,
1205 pacing checks, 101 control request checks and 99 device report checks - 1711
in total, all passing**, built with `-Werror -Wshadow -Wmissing-prototypes`.

### Target build

```bash
idf.py --preview set-target esp32s31
idf.py --preview build
```

Builds the component, the host stack and the application that uses it, with no
warnings. Two configurations are verified on ESP-IDF v6.1.1 for the ESP32-S31:
the default one, with the UAC 1.0 support, and one with
`CONFIG_UAC2_DISABLE_UAC1=y`, which drops the 1.0 parser from the image.

The ESP32-S31 is the only target that is built and tested. Nothing in this
repository has been compiled for another chip, so no other target can be
claimed to work.

### On hardware

The board sessions were run on an ESP32-S31 with a UAC 2.0 device attached to
the OTG port, playing a test loop that is generated at build time and stored in
the flash (or a generated 440 Hz tone when the partition is missing). Every
board session of this component ran on an **ESP32-S31**; no other chip has
been tested with it.
`uac2_stream_get_stats()` reports the counter set that identifies the classic
failure modes:

| Counter | Meaning when it grows |
| --- | --- |
| `transfer_errors` | Transfer failed on the bus — check power and the active alternate setting |
| `underruns` | The application could not keep the pipeline fed; transfers were padded with silence |
| `urbs_skipped` | At least one service period in the transfer was missed — the pacing is overrunning the bus |
| `feedback_updates` | Accepted explicit feedback values; a flat counter means the device is not talking |
| `feedback_ppm` | Signed deviation of the last feedback value from the nominal rate, in parts per million |
| `periods_scheduled` | Service periods the driver put on the bus |
| `periods_empty` | Periods that came back without payload — the device answered with an empty packet |
| `periods_missed` | Periods that elapsed with no transfer covering them — the host was not ready |
| `frames_moved` | Audio frames that actually crossed the bus; its growth per window is the real rate |

Board sessions have been run against a MOONDROP FreeDSP Mini (`35D8:98D4`,
UAC 2.0, High Speed). They covered 48 kHz stereo playback in 16, 24 and 32 bit,
the capture direction, the per channel Feature Unit controls, the optional
class controls (which this device answers with silence rather than a STALL),
the playback of a loop stored in the flash, suspend and resume, a disconnect
followed by a reconnection driven from software, physical unplug and replug
cycles on both the 1.5.0 and the 1.6.1 stack, and the three hot plug policies
of the session API. The firmware of the current release (ESP-IDF v6.1.1)
measures 99.80 % to 100.15 % of the nominal rate on playback and 99.80 % to
100.00 % on capture over a 240 s session of 5 s windows, with
`transfer_errors`, `underruns` and `periods_empty` at zero. A UAC 1.0 device
and a high bandwidth endpoint have not been exercised on hardware.

## Code style

The component is written to be read and maintained, not to be short. The rules
are few, and they are checked mechanically during development, so a change that
breaks one fails instead of waiting to be noticed:

* **K&R braces** - the opening brace stays on the line of the statement it
  belongs to;
* **one thing per line** - a condition, a statement, a declaration or a comment,
  and nothing else beside it. A guard clause is three lines, not one;
* **at most 100 columns**, no tabs, no trailing whitespace, LF line endings;
* **English comments**, short, and only where the code does not speak for
  itself;
* **a blank line between the top level definitions**, and inside a function
  between the steps that a reader would otherwise have to disentangle.

The check rejects a one-line block, a case with two statements, a top level
definition without a blank line in front of it, two blank lines in a row, a
line that is too long, a tab, trailing whitespace, a CRLF line ending, a
non-ASCII character or a declaration that nothing references.

---

## Limitations

These are the capabilities that are **not** implemented. They are named here
rather than left to be discovered, and each of them is a limitation of the
hardware or of the specifications, not a shortcut.

* UAC 2.0 and UAC 1.0 are supported. A device that announces neither release is
  reported through `UAC2_HOST_EVENT_DEVICE_UNSUPPORTED` with reason
  `UAC2_UNSUPPORTED_NOT_UAC2`; with `CONFIG_UAC2_DISABLE_UAC1` a 1.0 device is
  reported the same way.
* Format Type I (PCM / IEC61937) only. Type II and Type III formats are
  reported but cannot be streamed, and a Type I setting that declares no linear
  format (`RAW_DATA`) is refused as well.
* One alternate setting per stream is active at a time, as the specification
  requires. Switching rates re-opens the stream.
* The driver does not implement the device's implicit feedback path; it paces
  from the rate alone and corrects from explicit feedback when it exists.
* Isochronous endpoints only. Bulk and interrupt audio endpoints are out of
  scope of UAC 2.0.
* A full speed isochronous endpoint has to declare `bInterval` 1, as USB 2.0
  table 9-13 requires. The controller spaces the packets of a transfer by
  2^(bInterval - 1) frames, so an endpoint that declares more would be sampled
  at a rate the driver does not pace. Such a setting is not listed, not
  selected and refused with `ESP_ERR_INVALID_SIZE` if it is asked for. The
  same limit applies to high speed endpoints whose interval does not fit the
  controller's periodic transfer list.
* High bandwidth endpoints (`packet_mult > 0`) are accepted but the transfer
  layout schedules one transaction per service period, so such a device runs
  below its declared bandwidth.
* Streaming from a source that lives in the flash costs the host CPU on this
  board, and the cost is **not** limited to the task that reads it. A raw flash
  read (`esp_partition_read()`) disables the cache of the whole chip while it
  runs, so every task on every core loses its instructions: on the rev11
  carrier board the capture side, which never touches the flash, lost 1.3 % of
  its frames
  because the playback task was reading the samples. Read the samples through a
  **memory mapping** of the partition (`esp_partition_mmap()`) instead - the
  cache stays enabled, and the same measurement shows the capture side back at
  99.99 % and a 32 KiB block read down from 5.0 ms to 2.3 ms. A source in PSRAM
  does not pay it at all.
* `uac2_stream_write()` is a convenience, not a streaming path: it submits the
  frames it was given, and the driver pads the rest of the transfer with silence,
  which it also reports as `UAC2_STREAM_EVENT_UNDERRUN` and counts in `underruns`. Writing less
  than a whole transfer therefore puts a gap of silence on the wire. Use the
  zero-copy path (`uac2_stream_tx_acquire()` / `uac2_stream_tx_commit()`) for a gapless stream.
* The stream rate is still the application's service cadence, not the
  negotiated rate. The transmit path paces by counting submissions rather than
  by elapsed time, and the receive path resubmits a URB only when the
  application releases it, so an application that stalls longer than
  `UAC2_BUFFER_MS` produces a slow clock instead of an error. Sizing the buffer
  by time rather than by packet count is what keeps the coupling out of the
  audio - with 10 ms committed the measured rate is 99.5 % to 100.4 % on
  playback and 97.3 % to 99.0 % on capture - but the coupling itself is
  unchanged: a wall-clock pacing generator and a URB lifecycle that does not
  depend on the application are still not implemented.
* A missing service period is reported, but not prevented. The
  controller reports an empty period as a completed transfer with zero bytes,
  and only a descriptor that was never executed becomes a skipped one, so
  `transfer_errors`, `underruns` and `urbs_skipped` still cannot see either
  loss mode. `periods_empty`, `periods_missed` and `frames_moved` can: on the
  rev11 carrier board the remaining capture gap is entirely in `periods_empty`
  (about 1.5 % of the periods), which is the device or the controller and not
  the host's buffering.
* The control channel cannot be recovered *inside the stack* once a device
  has left a class request unanswered. The USB Host library gives the
  application no way to abort a transfer on the default endpoint
  (`check_ep_addr()` rejects the endpoint address 0) and the controller has no
  transfer timeout, so the unanswered transfer keeps the endpoint blocked. The
  driver reports this as
  `ESP_ERR_INVALID_STATE` on every later request and
  `uac2_host_get_ctrl_channel_state()` returns
  `UAC2_CTRL_CHANNEL_BLOCKED`. What does clear it is a re-enumeration, and
  that can be forced from software: `usb_host_lib_set_root_port_power(false)`,
  close every stream on `UAC2_HOST_EVENT_DEVICE_DISCONNECTED`, then
  `usb_host_lib_set_root_port_power(true)`. This is verified on the rev11
  carrier board - the device is freed, the port is recycled and the device enumerates
  again - but it is an application-level sequence, not a driver call, because
  it affects every device on the root port.
* **External hubs are not supported.** The component drives one UAC device on
  the root port of the host controller. The USB Host stack *can* drive a device
  behind a hub (`CONFIG_USB_HOST_HUBS_SUPPORTED`, which is off by default upstream),
  but that path has never been exercised with this component, so it is not
  supported here: the downstream port events of a hub take a different path
  in the stack (`ext_hub_port_*`) and the component has no device tree
  assumption for them. An integrator who needs it has to verify it themselves.
* The playback gate belongs to the driver and not to a device: with several
  devices attached at the same time it covers all of them. The session that
  the driver reports describes the device that was attached last.
* Hot plug only works if the application closes its streams on the disconnect
  event. The host stack recycles the root port - and with it the debounce lock
  that decides whether the controller may report a new connection - only once
  the last client reference to the device is gone, and
  `usb_host_device_close()` refuses to close a device whose interfaces are
  still claimed. The driver halts the endpoints, releases the interfaces and
  closes the device when the last stream of a gone device is closed, and
  retries the last two steps while the library retires the transfers of the
  removed device; an application that only sets its handles to NULL keeps the
  device alive and disables reconnection for the rest of the session.

## License

Apache-2.0. Every source file of the component carries the SPDX identifier
`Apache-2.0`.
