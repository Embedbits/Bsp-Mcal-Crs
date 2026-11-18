# CRS Peripheral Driver

This module provides an abstraction layer for the **clock recovery system** (`CRS`) of STM32 MCUs: the automatic trimming of the
48 MHz internal oscillator (HSI48) against a reference - the start-of-frame packets of the USB, the 32.768 kHz LSE or a
signal on a pin - so that the oscillator is accurate enough for a **crystal-less USB** and for other interfaces that need
a precise 48 MHz without an external crystal. It offers the selection and the scaling of the synchronization source, the
automatic and the manual trimming, the error limit, the status and the interrupts. It is a low-level MCAL module: it owns
the CRS hardware, the application and the other modules never touch the registers.

The public interface (`Crs_Port.h`, `Crs_Types.h`) is **identical for all supported families**. The implementation
for a family lives in its own branch (`Dev/<Family>` for development, `Releases/<Family>` for the released versions), so
a module or an application written against the interface does not change when the MCU family changes.

This README is the landing page and the **specification of the interface** (master). The family branches contain their
own README with everything that is specific to the family: the instances of the device, their settings and the status of
the implementation.

> **Status (STM32H7, branch `Dev/STM32H7`): implemented (version 0.1.0).** Port of the STM32H5 module (the same CRS registers
> and register protocols: RM0433, RM0399, RM0455, RM0468 and RM0477 for STM32H7R / STM32H7S, built with this branch as the Ral
> family STM32H7RS). The interface below is implemented in `Crs_Port.h` / `Crs_Types.h` as on STM32H5, the registers are
> accessed only by the private `Crs_Reg.c/h`. The module compiles without warnings for the 22 STM32H7 lines, for the Cortex-M4
> of the 6 dual-core lines and for the 4 STM32H7R / STM32H7S lines. Unit tests (Unity + CMock + RegMem, 99 test cases) pass
> on STM32H723, H743, H755, H7A3, H7B3, H7R3 and H7S7. Integration tests: the firmware builds for every STM32H7 and
> STM32H7R / STM32H7S preset; all 11 cases pass on NUCLEO-H723ZG, NUCLEO-H7A3ZI-Q and NUCLEO-H755ZI-Q (Cortex-M7), also the
> trimming against the LSE crystal of the boards and the missing reference after one software synchronization event (the
> frequency error counter starts with the first synchronization event on STM32H7 as well); NUCLEO-H7S3L8 not run (board not
> connected). The case of the HSI48 trimming of the Rcc module (STM32H5) does not exist on STM32H7.
>
> Notes of the STM32H7 implementation:
> - **Sources** (`crs_SyncSource_t`, the sources of the line only): `CRS_SYNC_SRC_USB_SOF` (SYNCSRC = 2, reset value: USB1 OTG HS
>   on the STM32H7 lines, OTG_FS on STM32H7R / STM32H7S), `CRS_SYNC_SRC_LSE` (1), `CRS_SYNC_SRC_PIN` (0) and SYNCSRC = 3:
>   `CRS_SYNC_SRC_USB2_SOF` (USB2 OTG FS) on STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757,
>   `CRS_SYNC_SRC_USB_HS_SOF` (OTG_HS) on STM32H7R / STM32H7S, reserved on the other lines (reference manuals, CRS
>   interconnection; ST HAL / LL definitions). The `CRS_SYNC` pin is PB3 (AF10) on all lines (STM32CubeMX database;
>   `crs_SyncPin_t`: `CRS_SYNC_PIN_PB3`,
>   `CRS_SYNC_PIN_UNUSED`; the pin is the JTDO / TRACESWO pin after the reset). `Crs_InitSyncGpio` configures it (call it before
>   `Crs_Init` with `CRS_SYNC_SRC_PIN`), the pin has no instance item in its name because the CRS has one instance. The trim is
>   6 bits wide (`CRS_TRIMMING_MIN` ... `CRS_TRIMMING_MAX` = 0 ... 63, `CRS_TRIMMING_DEFAULT` = 32).
> - **Calculation.** `SyncFrequency` is the frequency after the prescaler. The number of ticks between two events is
>   `round( target / sync )`, `RELOAD = ticks - 1` (the rounding is the difference to the truncating formula of the
>   specification, it halves the error of the target: 32768 Hz gives 1465 ticks). The error limit `FELIM` is the half of the trimming
>   step of the HSI48 in ticks, rounded up (typical step of the datasheet: 0.17 % on STM32H742 / H743 / H750 / H753 - DS12110,
>   DS12556, DS12117 - 41 for 48000 ticks; 0.175 % on the other lines - 42 for 48000 ticks). A combination is rejected before any
>   register is written when the ticks do not fit the 16-bit counter or `RELOAD` is not above `128 * FELIM` (reference manual): for the
>   48 MHz target the synchronization frequency is 733 Hz ... 369 kHz. The target frequency has to be inside the guaranteed trimming
>   coverage of the HSI48 (48 MHz +-4.7 %).
> - **State.** The state follows the last synchronization event: any error event (`TRIMOVF`, `SYNCMISS`, `SYNCERR`) is
>   `CRS_SYNC_ERROR`, `SYNCWARNF` (error from three times the limit, two trimming steps) is `CRS_SYNC_WARNING`, `SYNCOKF` is
>   `CRS_SYNC_OK` when the captured error is below the limit, otherwise `CRS_SYNC_TRIMMING` (one more step is needed; the state
>   after the start until the first event is `CRS_SYNC_TRIMMING` too), `CRS_SYNC_OFF` while the trimming is stopped. The thresholds
>   are the ones of the hardware flags (the description "above half of the limit" of the specification is replaced by them). The
>   flags are sticky. They are evaluated (the stored state is updated from all pending events, so no event is lost) and
>   acknowledged in three places only: by the interrupt handler (all flags, the callbacks are called), by `Crs_Task` (polling,
>   only the flags without an enabled interrupt) and by the explicit function `Crs_Set_EventsClear` (see below). **No getter has a
>   side effect:** `Crs_Get_SyncState` returns the stored state (`CRS_SYNC_OFF` while the trimming is stopped, an error when the
>   module is not initialized), it does not evaluate the pending events, does not clear a flag and writes no register; the other
>   getters (`Crs_Get_FrequencyError`, `Crs_Get_Trimming`, `Crs_Get_IrqPriority`, `Crs_Get_DefaultConfig`, `Crs_Get_ModuleVersion`) only
>   read. `Crs_Get_FrequencyError` returns the captured error (ticks, `CRS_ERROR_DIR_UP` / `DOWN`). **The stored state is stale unless
>   the application calls `Crs_Task` periodically, uses the callbacks (the interrupt handler evaluates the events), or calls
>   `Crs_Set_EventsClear` before it reads the state.**
> - **Acknowledgement of events** (`crs_Event_t`, `crs_EventMask_t` in `Crs_Types.h`; the function is an addition to the interface of
>   the specification, the other families take it over with the same signature): `Crs_Set_EventsClear( eventMask )` first evaluates all
>   pending events (the stored state is updated as by `Crs_Task`) and then acknowledges the pending events selected by the mask
>   (`CRS_EVENT_SYNC_OK`, `CRS_EVENT_SYNC_WARNING`, `CRS_EVENT_EXPECTED_SYNC`, `CRS_EVENT_TRIM_LIMIT`, `CRS_EVENT_SYNC_MISSED`,
>   `CRS_EVENT_SYNC_OUT_OF_RANGE`, `CRS_EVENT_ERROR_ANY`, `CRS_EVENT_ALL`). No callback is called, also for an event with an enabled
>   interrupt. The three error events share one acknowledge bit of the hardware: a selected pending error event acknowledges all pending
>   error events (their evaluation is stored as `CRS_SYNC_ERROR`). Events which are not selected stay pending. The empty mask
>   (`CRS_EVENT_NONE`) evaluates and acknowledges nothing. A mask with a bit which is not an event and a module which is not initialized
>   return `CRS_REQUEST_ERROR` before any register is written. The function is not refused while the trimming is stopped (nothing in the
>   module requires it): the state stays `CRS_SYNC_OFF` and the pending selected flags are acknowledged as by the interrupt handler.
> - **Interrupt.** Each configured callback enables its interrupt (`ESYNCIE`, `SYNCOKIE`, `SYNCWARNIE`, `ERRIE`), the NVIC line is
>   activated when at least one callback is configured. The callbacks are `crs_ExpectedSyncIsr_t`, `crs_SyncOkIsr_t`,
>   `crs_SyncWarningIsr_t` (no parameter) and `crs_ErrorIsr_t` with the error mask `crs_Error_t` (`CRS_ERROR_TRIM_LIMIT`,
>   `CRS_ERROR_SYNC_MISSED`, `CRS_ERROR_SYNC_OUT_OF_RANGE`). A synchronization source of 32768 Hz without prescaler raises one event
>   per 30 us, so use the prescaler (32 gives 1024 Hz) when the OK or the expected synchronization callback is configured.
> - **Start and stop.** `Crs_Init` writes the configuration and the start trim and leaves the trimming stopped, the configuration
>   is refused while the trimming runs. `Crs_Set_AutoTrimActive` checks through the Rcc module that the HSI48 oscillator runs (an
>   error otherwise, the module never starts it), clears the flags and sets `AUTOTRIMEN` and `CEN`. The LSE is not checked (a missing
>   reference is reported as `CRS_SYNC_ERROR`). `Crs_Set_Trimming` needs the automatic trimming stopped, `Crs_Set_SoftwareSync` needs it
>   running. `Crs_Deinit` stops the trimming, disables the interrupts and the CRS clock, the oscillator keeps the last trim. Every
>   register write is verified by a read-back, on a mismatch `Crs_Init` deinitializes the module and returns an error.
> - **One driver.** The Rcc module of the STM32H7 family does not use the CRS registers. `Crs_Init` is refused (error, nothing
>   changed) while `CEN` or `AUTOTRIMEN` is set by another driver.
> - **Hardware limit of the error acknowledgement.** The three error flags (`TRIMOVF`, `SYNCMISS`, `SYNCERR`) are cleared by one
>   acknowledge bit (`ERRC`), the hardware has no separate bit per error flag. When an error event is pending, the evaluation reads the
>   status register and then writes `ERRC`; an error event that arrives between the read and the write is acknowledged without
>   evaluation (it is neither reported in the error mask of the callback nor stored; while the trimming runs the stored state is
>   `CRS_SYNC_ERROR` already because of the earlier error event). The module cannot avoid it.
> - **Device errata of the STM32H7 lines (bug AB#2317).** ES0392 Rev 15 2.2.3 "Clock recovery system synchronization with USB
>   SOF does not work" (STM32H742 / H743 / H750 / H753, revision Y only): the synchronization by the start of frame of the USB
>   does not work, the workaround is the LSE as the source; the module does not read the silicon revision, the application
>   selects `CRS_SYNC_SRC_LSE` on a device of revision Y. ES0445 Rev 6, ES0478 Rev 12, ES0491 Rev 9 and ES0596 Rev 10 list no
>   CRS erratum.

---

## Intent and purpose

- The HSI48 is a free-running RC oscillator: after the factory calibration it is accurate to a few percent, which is not
  enough for the USB full-speed (0.25 %) and is marginal for other protocols. The CRS compares the oscillator with a
  reference, counts the frequency error over every reference period and **trims the oscillator by itself**, without the CPU,
  until the error is inside the limit. A USB device then needs no crystal at all.
- The user describes **what the clock is and what the reference is** - "48 MHz, synchronized to the USB frame at
  1 kHz" - and the module calculates the reload value of the counter, the frequency error limit and the prescaler,
  selects the synchronization source, starts the automatic trimming and reports when the synchronization is reached.
- The status matters: a device that starts the USB communication before the oscillator is trimmed fails to enumerate. The
  module gives a **synchronized** state (`CRS_SYNC_OK`), the warning (the error is close to the limit) and the error (the
  trim reached its limit or the reference is missing) and tells the direction of the error.
- The module hides the differences between the families: the width of the trim value, the synchronization sources, the
  oscillator that is trimmed (HSI48) and the interrupt line differ, the interface stays the same.

What the module is **not**: it does not enable the HSI48 itself (the RCC module starts the oscillator when a peripheral
selects it) and it does not handle the USB - the Usb module asks for the synchronization when it starts in the crystal-less
mode.

---

## Concept

The CRS has a 16-bit down counter that is reloaded by every synchronization event and a capture of the counter value at the
event; the difference from the expected value is the **frequency error** and its sign is the direction. The module works with:

| Item | Meaning |
|---|---|
| **Target frequency** | The frequency of the trimmed oscillator in Hz (48 MHz). |
| **Synchronization source** (`crs_SyncSource_t`) | `CRS_SYNC_SRC_USB_SOF` (the start-of-frame of the USB, 1 kHz), `CRS_SYNC_SRC_LSE` (32.768 kHz), `CRS_SYNC_SRC_PIN` (an external signal on the `CRS_SYNC` pin) - only the sources of the device. |
| **Synchronization frequency** | The frequency of the reference in Hz (after the prescaler); the module calculates the reload value `target / sync - 1` and rejects a combination that does not fit the 16-bit counter. |
| **Prescaler and polarity** | The division of a fast external reference (1, 2, 4 ... 128) and the active edge of the pin. |
| **Error limit** | The frequency error in ppm that is still considered synchronized (derived from the target and the oscillator step). |
| **Trimming mode** | Automatic (the hardware adjusts the trim after every event) or manual (the application writes the trim, for a fast start from a known value). |

Rules:

1. `Crs_Init` configures the source, the frequencies and the limit and leaves the trimming **stopped**; `Crs_Set_AutoTrimActive` starts it.
   The module checks that the oscillator is running (an error otherwise - the RCC module starts it).
2. The configuration is changed only while the automatic trimming is stopped.
3. `Crs_Get_SyncState` returns the stored state `CRS_SYNC_OFF`, `CRS_SYNC_TRIMMING` (the error is outside the limit, the trim is moving), `CRS_SYNC_OK`,
   `CRS_SYNC_WARNING` (the error is above half of the limit), `CRS_SYNC_ERROR` (the trim is at its limit, or the reference does not arrive);
   the getter has no side effect and does not evaluate the events, so the application calls `Crs_Task` periodically, uses the callbacks, or calls
   `Crs_Set_EventsClear` (it evaluates the pending events and acknowledges the selected ones); otherwise the stored state is stale.
   `Crs_Get_FrequencyError` returns the last error and its direction.
4. `Crs_Set_Trimming` writes a manual trim (for example the value stored from the last run) and `Crs_Get_Trimming` reads the current one, so an
   application can start from a known trim and reach the synchronization immediately.
5. `Crs_Set_SoftwareSync` generates one synchronization event by the software (a test or a one-shot calibration).
6. The callbacks (expected synchronization, synchronization OK, warning, error) are called from the interrupt; the flags are cleared
   by the module (by the interrupt handler, by `Crs_Task` for the events without an enabled interrupt, and by `Crs_Set_EventsClear`).

---

## Supported families

Every family gets its own story, its own tasks and its own branches `Dev/<Family>` and `Releases/<Family>` cut from this
master.

| Family | Branch | Clock recovery | Status |
|---|---|---|---|
| STM32H5 | `Dev/STM32H5` | `CRS` of the HSI48, 6-bit trim, sources USB SOF / LSE / `CRS_SYNC` pin (PB3) / USB OTG HS SOF (STM32H5E5, STM32H5F5), TrustZone aliases | implemented (0.1.0) |
| STM32U5 | `Dev/STM32U5` | `CRS` | planned |
| STM32G4, STM32L4 | `Dev/STM32G4`, `Dev/STM32L4` | `CRS` on the lines with the HSI48 | planned |
| STM32H7 | `Dev/STM32H7` | `CRS` of the HSI48, 6-bit trim, sources USB SOF (USB1 OTG HS; OTG_FS on STM32H7R / STM32H7S) / LSE / `CRS_SYNC` pin (PB3) / USB2 OTG FS SOF (STM32H74x / H75x) / OTG_HS SOF (STM32H7R / STM32H7S) | implemented (0.1.0) |
| STM32U3 | `Dev/STM32U3` | device dependent | planned |
| STM32F4, STM32F7 | `Dev/STM32F4`, `Dev/STM32F7` | no CRS on the device - the module is a stub that returns `CRS_REQUEST_ERROR` | planned |

A function without a meaning in a family stays in the interface, returns `CRS_REQUEST_ERROR` and suppresses the unused
parameters (for example a synchronization source the device does not have, the manual trim on a family without it).

---

## Public interface in short (proposal)

| Group | Functions |
|---|---|
| Module management | `Crs_Get_ModuleVersion`, `Crs_Init`, `Crs_Deinit`, `Crs_Task`, `Crs_Get_DefaultConfig` |
| Control | `Crs_Set_AutoTrimActive`, `Crs_Set_AutoTrimInactive`, `Crs_Set_Trimming`, `Crs_Get_Trimming`, `Crs_Set_SoftwareSync` |
| State | `Crs_Get_SyncState`, `Crs_Get_FrequencyError`, `Crs_Set_EventsClear` |
| Interrupts | `Crs_Set_IrqPriority` / `Get`, the callbacks are a part of the configuration |
| Pins | `Crs_InitSyncGpio` |

```c
crs_ModuleVersion_t Crs_Get_ModuleVersion      ( void );

crs_RequestState_t  Crs_Init                   ( const crs_Config_t * const crsConfig );
crs_RequestState_t  Crs_Deinit                 ( void );
void                Crs_Task                   ( void );
crs_RequestState_t  Crs_Get_DefaultConfig      ( crs_Config_t * const crsConfig );

crs_RequestState_t  Crs_Set_AutoTrimActive     ( void );
crs_RequestState_t  Crs_Set_AutoTrimInactive   ( void );
crs_RequestState_t  Crs_Set_Trimming           ( crs_Trimming_t trimming );
crs_RequestState_t  Crs_Get_Trimming           ( crs_Trimming_t * const trimming );
crs_RequestState_t  Crs_Set_SoftwareSync       ( void );

crs_RequestState_t  Crs_Get_SyncState          ( crs_SyncState_t * const syncState );
crs_RequestState_t  Crs_Get_FrequencyError     ( crs_FreqError_t * const frequencyError );
crs_RequestState_t  Crs_Set_EventsClear        ( crs_EventMask_t eventMask );
```

Every function returns `CRS_REQUEST_OK` / `CRS_REQUEST_ERROR` and checks its parameters and the state of the module
before it touches a register. The getters have no side effect (they never evaluate or clear the events); the events are
evaluated by the interrupt handler, by `Crs_Task` and by `Crs_Set_EventsClear`, so the application calls `Crs_Task`
periodically, uses the callbacks, or calls `Crs_Set_EventsClear` before it reads the state, otherwise the stored state is stale.

| Type | Meaning |
|---|---|
| `crs_Config_t` | Synchronization source, synchronization frequency, target frequency, prescaler, polarity, the start trim, callbacks, interrupt priority |
| `crs_SyncState_t` | `CRS_SYNC_OFF`, `CRS_SYNC_TRIMMING`, `CRS_SYNC_OK`, `CRS_SYNC_WARNING`, `CRS_SYNC_ERROR` |
| `crs_FreqError_t` | The error in counter ticks and the direction (`CRS_ERROR_DIR_UP` / `DOWN`) |
| `crs_EventMask_t` | Bit mask of the events (`crs_Event_t`: `CRS_EVENT_SYNC_OK`, `CRS_EVENT_SYNC_WARNING`, `CRS_EVENT_EXPECTED_SYNC`, `CRS_EVENT_TRIM_LIMIT`, `CRS_EVENT_SYNC_MISSED`, `CRS_EVENT_SYNC_OUT_OF_RANGE`, `CRS_EVENT_ERROR_ANY`, `CRS_EVENT_ALL`) acknowledged by `Crs_Set_EventsClear` |
| `crs_Trimming_t` | The trim value of the oscillator (the width of the family) |

---

## Usage

### Crystal-less USB: HSI48 synchronized to the USB frame

```c
#include "Crs_Port.h"

crs_Config_t       crsConfig;
crs_SyncState_t    syncState = CRS_SYNC_OFF;

(void)Crs_Get_DefaultConfig( &crsConfig );

crsConfig.SyncSource    = CRS_SYNC_SRC_USB_SOF;
crsConfig.SyncFrequency = 1000u;                    /* one frame per millisecond */
crsConfig.TargetFrequency = 48000000u;

(void)Crs_Init( &crsConfig );
(void)Crs_Set_AutoTrimActive();

/* the Usb module connects after; the getter returns the stored state, the events are evaluated by Crs_Task
   (or by the callbacks, or by Crs_Set_EventsClear) */
for( uint32_t tryIdx = 0u;
     ( CRS_SYNC_OK != syncState ) &&
     ( 1000u       >  tryIdx    );
     tryIdx++ )
{
    Crs_Task();

    (void)Crs_Get_SyncState( &syncState );
}
```

### Calibration against the LSE and a stored trim

```c
crsConfig.SyncSource      = CRS_SYNC_SRC_LSE;
crsConfig.SyncFrequency   = 32768u;
crsConfig.StartTrimming   = storedTrimming;            /* the value read by Crs_Get_Trimming at the last run */
(void)Crs_Init( &crsConfig );
(void)Crs_Set_AutoTrimActive();
```

---

## Behaviour and limits

- **USB frame.** The USB source works only while the host sends the frames (a connected, not suspended bus); in the
  suspend the synchronization is lost and `CRS_SYNC_WARNING` or `CRS_SYNC_ERROR` appears, the trim keeps the last value.
- **Range.** The trim range covers the oscillator spread; a value at the end of the range (`CRS_SYNC_ERROR`) means the reference does not
  match the target (a wrong frequency in the configuration, a missing signal).
- **Counter range.** `target / sync` must fit the 16-bit reload, so a 48 MHz target needs a synchronization of at least about 732 Hz; the
  module rejects the rest (a faster reference is divided by the prescaler of the source).
- **Time to lock.** The automatic trimming needs a number of synchronization events (milliseconds with the USB frame); the stored trim shortens it.
- **Not part of the first version:** the trimming of the other oscillators (MSI with the LSE on the families that have the hardware
  PLL mode is a feature of the RCC module), the history of the trim for the temperature drift, the combination with the SOF
  interrupt of the Usb module.

---

## Dependencies

- **Rcc** - peripheral clock, reset, the HSI48 oscillator (checks and requests it)
- **Nvic** - interrupt
- **Gpio** - the `CRS_SYNC` pin
- **Usb** - the consumer of the synchronized clock (the USB source of the frames is a hardware signal)
- **RAL (Register Abstraction Layer)** - used internally to access the registers

All mandatory RCC, NVIC and GPIO configurations are handled internally.

---

## Testing

- **Unit tests** (host, Unity + CMock + RegMem): the reload value and the error limit calculation for the supported
  source / frequency combinations and the rejected ones, the state machine of the synchronization (trimming, OK, warning, error), the
  rules of the rejected changes while the trimming runs, the manual trim, the callbacks.
- **Integration tests** (target, probe-rs): the HSI48 trimmed against the LSE measured by a timer, the lock time, the
  error state with the missing reference, the USB enumeration without a crystal.

---

## Interface conventions

The module follows the common rules of the MCAL layer, so that it behaves like the other modules:

- **Lists instead of free members.** Everything that the hardware restricts (the pins, the kernel clock sources, the DMA
  channels, the triggers and the other selectable sources) is a `typedef enum` list with exactly the items that are valid
  for the device line; a pin is an item `CRS_<SIGNAL>_PIN_<INSTANCE>_P<port><pin>` and there is an `*_UNUSED` item. A choice
  that is not in the list cannot be written.
- **Own peripheral only.** The module calls only the registers / LL functions of its own peripheral. The clocks, the
  interrupts, the pins, the DMA and the EXTI lines go through the API of the Rcc, Nvic, Gpio, Gpdma and Exti modules; a
  missing function is added to that module, it is not bypassed.
- **Init verifies itself.** `Crs_Init` checks the result at the end; when it is not as required, the module is
  deinitialized and an error is returned. The waiting for the hardware is a loop on the register state with a timeout,
  never a blind delay.
- **Transfer modes.** Where the module moves data, the POLL (served by `Crs_Task`), ISR and DMA modes have the same
  configuration structure, the same request and the same callbacks (error, half transfer, transfer complete).
- **Flags and states are enums of the module** (`crs_FunctionState_t`, `crs_FlagState_t`), the limits and the constants are
  named, there are no magic numbers in the interface.
- **Unsupported functions stay.** A function without a meaning in a family keeps its signature, suppresses the unused
  parameters and returns `CRS_REQUEST_ERROR`.
- **Documentation.** Every function and type has a Doxygen description, the main header has the `\defgroup`.

---

## Repository layout and branches

The master holds this README and the license. The family branches (`Dev/<Family>`, `Releases/<Family>`) hold:

| Path | Content |
|---|---|
| `README.md` | README of the family: the instances of the device, specifics, errata, status |
| `Crs_Port.h`, `Crs_Types.h` | Public interface (identical in all families) |
| `Crs*.c`, `Crs.h` | Implementation of the family |
| `CMakeLists.txt` | Library `Crs_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + CMock + RegMem) |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

A change of the public interface is made in all families.

---

## CMake integration

```cmake
target_link_libraries( User_Lib PRIVATE Crs_Lib )
```

1. Link `Crs_Lib` to your CMake library.
2. Include `Crs_Port.h` in your project.
3. Configure the module as needed for your hardware.

---

## License

This project is licensed under the **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** - [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.
