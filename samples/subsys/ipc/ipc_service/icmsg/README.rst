.. zephyr:code-sample:: ipc-icmsg
   :name: IPC service: icmsg backend
   :relevant-api: ipc

   Send messages between two cores using the IPC service and icmsg backend.

Overview
********

This application demonstrates how to use IPC Service and the icmsg backend with
Zephyr. It is designed to demonstrate how to integrate it with Zephyr both
from a build perspective and code.

Building the application for nrf5340dk/nrf5340/cpuapp
*****************************************************

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/ipc/ipc_service/icmsg
   :board: nrf5340dk/nrf5340/cpuapp
   :goals: debug
   :west-args: --sysbuild

Open a serial terminal (minicom, putty, etc.) and connect the board with the
following settings:

- Speed: 115200
- Data: 8 bits
- Parity: None
- Stop bits: 1

Reset the board and the following message will appear on the corresponding
serial port, one is host another is remote:

.. code-block:: console

   *** Booting Zephyr OS build zephyr-v3.2.0-323-g468d4ae383c1  ***
   [00:00:00.415,985] <inf> host: IPC-service HOST demo started
   [00:00:00.417,816] <inf> host: Ep bounded
   [00:00:00.417,877] <inf> host: Perform sends for 1000 [ms]
   [00:00:01.417,114] <inf> host: Sent 488385 [Bytes] over 1000 [ms]
   [00:00:01.417,175] <inf> host: Wait 500ms. Let net core finish its sends
   [00:00:01.917,266] <inf> host: Stop network core
   [00:00:01.917,297] <inf> host: Reset IPC service
   [00:00:01.917,327] <inf> host: Run network core
   [00:00:01.924,865] <inf> host: Ep bounded
   [00:00:01.924,896] <inf> host: Perform sends for 1000 [ms]
   [00:00:02.924,194] <inf> host: Sent 489340 [Bytes] over 1000 [ms]
   [00:00:02.924,224] <inf> host: IPC-service HOST demo ended


.. code-block:: console

   *** Booting Zephyr OS build zephyr-v3.2.0-323-g468d4ae383c1  ***
   [00:00:00.006,256] <inf> remote: IPC-service REMOTE demo started
   [00:00:00.006,378] <inf> remote: Ep bounded
   [00:00:00.006,439] <inf> remote: Perform sends for 1000 [ms]
   [00:00:00.833,160] <inf> sync_rtc: Updated timestamp to synchronized RTC by 1)
   [00:00:01.417,572] <inf> remote: Sent 235527 [Bytes] over 1000 [ms]
   [00:00:01.417,602] <inf> remote: IPC-service REMOTE demo ended
   *** Booting Zephyr OS build zephyr-v3.2.0-323-g468d4ae383c1  ***
   [00:00:00.006,256] <inf> remote: IPC-service REMOTE demo started
   [00:00:00.006,347] <inf> remote: Ep bounded
   [00:00:00.006,378] <inf> remote: Perform sends for 1000 [ms]
   [00:00:01.006,164] <inf> remote: Sent 236797 [Bytes] over 1000 [ms]
   [00:00:01.006,195] <inf> remote: IPC-service REMOTE demo ended

Building the application for the PSOC™ Edge E84 kits
****************************************************

On :zephyr:board:`kit_pse84_eval` and :zephyr:board:`kit_pse84_ai` the host
image runs on the CM33 and the remote image on the CM55. The CM33 image is the
one to build, and sysbuild adds the CM55 one. ``west flash`` programs both.

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/ipc/ipc_service/icmsg
   :board: kit_pse84_eval/pse846gps2dbzc4a/m33
   :goals: flash
   :west-args: --sysbuild

The CM55 is a device of the CM33 image, in a power domain of its own inside
those of the system memory and the application subsystem. The host image takes
it into use when it has started (``CONFIG_INFINEON_PSE84_CM55_AUTOSTART``),
which turns the domains on in order and releases the core:

.. code-block:: console

   *** Booting Zephyr OS build v4.5.0 ***
   [00:00:00.000,000] <inf> pd_ifx_ppu: power-domain@52413000 on
   [00:00:00.000,000] <inf> pd_ifx_ppu: power-domain@54100000 on
   [00:00:00.000,000] <inf> pd_ifx_ppu: power-domain@54660000 on
   [00:00:00.001,000] <inf> pd_ifx_ppu: power-domain@54101000 on
   [00:00:00.003,000] <inf> ifx_cm55: cm55 released, boot 1, vectors at 0x60580000
   [00:00:00.003,000] <inf> host: IPC-service HOST demo started
   [00:00:00.060,000] <inf> host: Ep bounded
   [00:00:00.061,000] <inf> host: Perform sends for 1000 [ms]
   [00:00:01.061,000] <inf> host: Sent 352710 [Bytes] over 1000 [ms]
   [00:00:01.061,000] <inf> host: Wait 500ms. Let remote core finish its sends
   [00:00:01.561,000] <inf> host: Received 369337 [Bytes] in total
   [00:00:01.561,000] <inf> host: IPC-service HOST demo ended

Both kits bring out a single UART, which the host image uses, so the remote
image is built without a console. The host log reports the bytes it sent and
the bytes the remote sent back, which covers both directions.

The two images talk over channels of the SYSCPUSS IPC block and exchange the
data through the last 12 kB of SRAM bank 1, which the overlays take off the top
of the non-secure CM33 data region. Neither image of this sample uses that
region, but an application that runs a non-secure CM33 image as well has to
place the buffers somewhere else.

What the CM55 may reach is in the ``protection`` node of the host image's
overlay: its code, its data, the shared buffers and the mailbox. Everything
else is denied to it, so the remote image is built without a console, clock
control and GPIO, because a driver initializing another peripheral would take a
bus fault. A CM55 application that needs a peripheral of its own adds it to
that node.
