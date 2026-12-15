.. _can-protocol:

================================================================================
CAN Protocol
================================================================================

.. contents::
   :depth: 1
   :local:

This document describes the CAN Protocol.  For examples of usage, check out our :ref:`CAN Guide! <can-guide>`


Configuring ODrive for CAN
--------------------------------------------------------------------------------

Configuration of the CAN parameters should be done via USB before putting the device on the bus.

To set the desired baud rate, use :code:`<odrv>.can.config.baud_rate = <value>`.

Each powered axis uses a CANSimple node, configured with
:code:`axis.config.can.node_id` and :code:`axis.config.can.is_extended`.
On the MKS ODrive MINI, axis0 is the only powered axis. Its node handles all
CANSimple requests and cyclic messages. When upgrading from MINI 0.5.6 or the
0.5.7 build of 2026-12-02, move any host monitoring the axis1 heartbeat to
the axis0 node. The former axis1 node is silent even when a restored
configuration assigns it a node ID and cyclic message rates.

:code:`Get Encoder Estimates` (0x009) uses the selected load encoder even in
Idle, before the first closed loop. For example, setting
:code:`axis0.controller.config.load_encoder_axis = 1` and saving enables
the second encoder at boot. During closed-loop control and homing, feedback
follows the controller's active connection. In sensorless mode the position
field is zero and velocity comes from the sensorless estimator.
:code:`Get Encoder Count` still reports the raw axis0 counts. The second
encoder is available over Fibre at :code:`axis1.encoder`.

If the selected encoder is unavailable or the last control iteration did
not produce both finite estimates, the MINI skips that cyclic 0x009 frame
and leaves queries unanswered.
Masters should time out missing feedback. A measured zero is sent normally.
For absolute SPI encoders, the last control iteration must also have consumed
a new angle. Before the first angle or on a missed sample, the PLL can still
compute a finite estimate from a held angle. The MINI does not publish that
estimate on CAN, even for a single missed sample. A later SPI completion
only qualifies the estimate once the control loop has used it.

At startup and after :code:`ABS_SPI_COM_FAIL`, a change in absolute angle
can briefly look like motion while the encoder PLL settles. The MINI withholds
both cyclic and requested 0x009 frames for 20 PLL time constants of fresh
samples. At a constant :code:`encoder.config.bandwidth` this takes about
:code:`20 / bandwidth` seconds. At 8 kHz and the default 1000 rad/s, the
160th fresh angle qualifies the first estimate. At 500 rad/s it takes 320.
Allow for this delay and the cyclic message period when waiting for the first
frame. The window cannot advance with a non-positive or non-finite bandwidth
or with a gain that fails the PLL stability check.

An isolated miss does not restart the window. Once it has elapsed, reporting
resumes on the next fresh, finite pair. This affects CAN reporting only.
The control loop still uses the original PLL estimates and SPI fault threshold.

The node ID can be from 0 to 63 (0x3F) inclusive, or, if extended CAN IDs are used, from 0 to 16777215 (0xFFFFFF). 
If you want to connect more than one ODrive on a CAN bus, you must set different node IDs for the second ODrive or they will conflict and crash the bus.

Example Configuration
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code:: iPython
        
    odrv0.axis0.config.can.node_id = 3
    odrv0.can.config.baud_rate = 500000
    odrv0.save_configuration()
    odrv0.reboot()

Transport Protocol
--------------------------------------------------------------------------------

We've implemented a very basic CAN protocol that we call "CAN Simple" to get users going with ODrive. 
This protocol is sufficiently abstracted that it is straightforward to add other protocols such as CANOpen, J1939, or Fibre over ISO-TP in the future. 
Unfortunately, implementing those protocols is a lot of work, and we wanted to give users a way to control ODrive's basic functions via CAN sooner rather than later.

CAN Frame
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

At its most basic, the CAN Simple frame looks like this:

* Upper 6 bits - Node ID - max 0x3F (or 0xFFFFFF when using extended CAN IDs)
* Lower 5 bits - Command ID - max 0x1F

To understand how the Node ID and Command ID interact, let's look at an example

The 11-bit Arbitration ID is setup as follows:

:code:`can_id = axis_id << 5 | cmd_id`

For example, an Axis ID of :code:`0x01` with a command of :code:`0x0C` would be result in :code:`0x2C`:

:code:`0x01 << 5 | 0x0C = 0x2C`

Messages
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. csv-table:: CAN Messages
   :file: figures/can-protocol.csv
   :header-rows: 1
.. ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

All multibyte values are little endian (aka Intel format, aka least significant byte first).

:code:`Set Limits` (0x00F) requires an eight-byte data frame containing two
finite, non-negative float32 values, velocity in turn/s followed by current
in A. Both limits are applied together. Remote frames, legacy four-byte
velocity commands, other lengths and invalid values leave both limits
unchanged. To disable velocity setpoint clamping, set
:code:`axis0.controller.config.enable_vel_limit = False` through the Fibre
configuration interface. This leaves the overspeed check and the separate
torque-mode velocity limit unchanged.

.. note::

    * These messages are call & response. The Master node sends a message with the RTR bit set, and the axis responds with the same ID and specified payload.  
    * These CANOpen messages are reserved to avoid bus collisions with CANOpen devices.  They are not used by CAN Simple.  
    * On the MINI, address board-wide commands to the axis0 node.
	* You must send a valid GPIO pin number in the first byte to recieve coreect ADC voltage feedback. Since you're both sending and receiving data the RTR bit must be set to false.


Cyclic Messages
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Cyclic messages are sent by ODrive on a timer without a request. As of firmware verion `0.5.4`, the Cyclic messsages are:

.. list-table::
   :widths: 25 25 25 50
   :header-rows: 1

   * - ID
     - Name
     - Config Variable
     - Default Rate (ms)
   * - 0x01
     - Heartbeat
     - `heartbeat_rate_ms`
     - 100
   * - 0x09
     - Get Encoder Estimates
     - `encoder_rate_ms`
     - 10
   * - 0x03
     - Get Motor Error
     - `motor_error_rate_ms`
     - 0
   * - 0x04
     - Get Encoder Error
     - `encoder_error_rate_ms`
     - 0
   * - 0x1D
     - Get Controller Error
     - `controller_error_rate_ms`
     - 0
   * - 0x05
     - Get Sensorless Error
     - `sensorless_error_rate_ms`
     - 0
   * - 0x0A
     - Get Encoder Count
     - `encoder_count_rate_ms`
     - 0
   * - 0x14
     - Get Iq
     - `iq_rate_ms`
     - 0
   * - 0x15
     - Get Sensorless Estimates
     - `sensorless_rate_ms`
     - 0
   * - 0x17
     - Get Bus Voltage Current
     - `bus_vi_rate_ms`
     - 0


.. ID | Name | Rate (ms)
.. --:    | :--  | :--
.. 0x001 | ODrive Heartbeat Message | 100
.. 0x009 | Encoder Estimates | 10

.. Command ID | Message Name
.. :-- | :-- | :--
 .. 0x01 | `heartbeat_rate_ms` | Heartbeat
 .. 0x09 | `encoder_rate_ms` | Get Encoder Estimates
 .. 0x03 | `motor_error_rate_ms` | Get Motor Error
 .. 0x04 | `encoder_error_rate_ms` | Get Encoder Error
 .. 0x1D | `controller_error_rate_ms` | Get Controller Error
 .. 0x05 | `sensorless_error_rate_ms` | Get Sensorless Error
 .. 0x0A | `encoder_count_rate_ms` | Get Encoder Count
 .. 0x14 | `iq_rate_ms` | Get Iq
 .. 0x15 | `sensorless_rate_ms` | Get Sensorless Estimates
 .. 0x17 | `bus_vi_rate_ms` | Get Bus Voltage Current

Set the MINI's cyclic rates in :code:`axis0.config.can`. Setting all rates to
zero stops periodic transmission. Changing a rate from zero to a positive
interval over USB restarts that message even on an otherwise idle CAN bus.


Interoperability with CANopen
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

You can deconflict with CANopen like this:

* :code:`odrv0.axis0.config.can.node_id = 0x010` - Reserves messages 0x200 through 0x21F  
* :code:`odrv1.axis0.config.can.node_id = 0x018` on a second MINI - Reserves messages 0x300 through 0x31F

It may not be obvious, but this allows for some compatibility with CANOpen.  
Although the address space 0x200 and 0x300 correspond to receive PDO base addresses, we can guarantee they will not conflict if all CANopen node IDs are >= 32.  E.g.:

* CANopen nodeID = 35 = 0x23
* Receive PDO 0x200 + nodeID = 0x223, which does not conflict with the range [0x200 : 0x21F]

Be careful that you don't assign too many nodeIDs per PDO group.  Four CAN Simple nodes (32*4) is all of the available address space of a single PDO.  
If the bus is strictly ODrive CAN Simple nodes, a simple sequential Node ID assignment will work fine.

MINI 0.5.7 watchdog and fault snapshot
--------------------------------------------------------------------------------

With the axis watchdog enabled and ``strict_watchdog`` enabled in the axis CAN
configuration, valid position, velocity and torque setpoints refresh the watchdog.
Successfully entering closed-loop control also refreshes it. The position and
velocity messages require eight data bytes. Torque and requested state accept four
or eight. Setpoints with non-finite values and remote setpoints are ignored.
Polling feedback alone allows the watchdog to expire. New configurations default
to strict mode. A migrated 0.5.6 configuration uses the legacy feeding policy.

To read one diagnostic page, send a **data** frame with DLC 1 containing its page
number to ``(node_id << 5) | 0x1e``. The response on the same ID has DLC 8.
Byte 0 echoes the page, byte 1 is the format version (1), byte 2 is the snapshot
valid flag, and byte 3 is the axis state at disarm. Bytes 4 through 7 contain the
little-endian 32-bit page value. Unknown pages and remote requests receive no response.

====  ========================================================================================
Page  Value
====  ========================================================================================
0     STM32 RCC_CSR hardware reset flags; bits 25 through 31 retain their MCU meanings
1     First valid encoder sample, ms since boot
2     First active power-axis state machine with valid current samples, ms since boot
3     Time of the first fault disarm, ms since boot
4     Axis error bits
5     Motor error bits 0 through 31
6     Motor error bits 32 through 63
7     Encoder error bits
8     Controller error bits
9     System error bits
10    DC bus voltage at disarm (IEEE 754 float32, volts)
11    Age of the last accepted CAN setpoint at disarm, ms
12    Sensorless estimator error bits
13    Software reset caller (0 unknown, 1 API, 2 CAN, 3 save, 4 erase, 5 DFU, 6 failed save)
====  ========================================================================================

Pages 0, 1, 2 and 13 can be read before a fault. The time fields use
``0xffffffff`` when the event has not occurred. Page 2 applies to axis0 on the
MINI. Read pages 3 through 12 after byte 2 becomes 1. The first fault disarm
remains latched through ``clear_errors()`` until reboot. An ordinary requested
stop does not latch a snapshot. Time and elapsed milliseconds wrap at 32 bits.

Fibre exposes the same values at ``odrv0.system_stats.reset_flags``,
``odrv0.system_stats.software_reset_reason``, ``axis.encoder.first_valid_sample_ms``,
``axis.first_ready_ms`` and ``axis.fault_snapshot``. AMS diagnostics are available at
``axis.encoder.spi_transfer_error_count``, ``spi_parity_error_count`` and
``spi_error_flag_count``.

