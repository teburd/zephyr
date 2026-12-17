.. zephyr:code-sample:: pse84_multicore
   :name: PSOC Edge E84 multicore
   :relevant-api: ipc

   Start, stop and restart the Cortex-M55 of a PSOC Edge E84 from the
   Cortex-M33, with or without TF-M and MCUboot.

Overview
********

The PSOC™ Edge E84 has a Cortex-M33 with TrustZone and a Cortex-M55. Out of
reset only the Cortex-M33 runs, in the secure state, and it decides whether
the Cortex-M55 runs, what powers it and what it may reach.

This sample is two applications:

* The CM33 application starts the CM55, stops it when it asks or after six
  seconds, and starts it again three seconds later. It owns the console.
* The CM55 application, in :file:`remote`, blinks an LED and logs through the
  CM33. On each start it ends in a different way: it asks to be stopped, it
  carries on until it is told to stop, or it hangs and is reset.

The same two applications are built in several ways. The board target and one
sysbuild option choose which:

.. list-table::
   :header-rows: 1

   * - What runs
     - Board target
     - Sysbuild option
   * - Secure CM33 application and CM55 application
     - ``m33``
     - none
   * - The same, with the CM33 application copied to SRAM by extended boot
     - ``m33``
     - ``SB_CONFIG_CM33_RUNS_FROM_RAM=y``
   * - The same, with the CM33 application in RRAM
     - ``m33``
     - ``SB_CONFIG_CM33_RUNS_FROM_RRAM=y``
   * - TF-M, non-secure CM33 application and CM55 application
     - ``m33/ns``
     - none
   * - MCUboot in RRAM, then the three images above
     - ``m33/ns``
     - ``SB_CONFIG_BOOTLOADER_MCUBOOT=y``

TF-M and MCUboot are images the build adds. The applications do not change.

While the CM55 is off its power domains are off too. When the CM33
application does not execute from external flash (the RAM and RRAM builds),
that includes the domain the external flash controller is in.

How it is put together
**********************

Everything specific to a way of building is in devicetree overlays and Kconfig
fragments:

.. list-table::
   :header-rows: 1

   * - File
     - What it says
   * - :file:`socs/pse846gps2dbzc4a_m33.overlay`
     - The secure CM33 image: the CM55 as a device, and a ``protection`` node
       that lists the memory and the peripherals the CM55 may reach. It is
       denied everything else.
   * - :file:`socs/pse846gps2dbzc4a_m33_ns.overlay`
     - The non-secure CM33 image: the CM55 as a device, and what the image
       shares with the CM55 added to the protection TF-M applies. TF-M reads
       this devicetree.
   * - :file:`shared_memory.dtsi`
     - The memory both applications use: a control block and the log buffers.
   * - :file:`boards`, :file:`remote/boards`
     - The GPIO port of the LED, which the CM33 image gives to the CM55.
   * - :file:`ramload.overlay`, :file:`rram.overlay` and their ``.conf``
     - Where the secure CM33 image runs from.
   * - :file:`mcuboot.overlay`, :file:`sysbuild/mcuboot.conf`
     - Where the CM55 image's vector table is behind its image header, and
       the number of images MCUboot starts.

What is the same for every application on this SoC is not in the sample. The
power domains, the protection controllers and the CM55 node come from
:file:`pse84_cm55_s.dtsi` and :file:`pse84_cm55_ns.dtsi` in the SoC's
devicetree directory, which the overlays include.

A board of your own needs the memory regions the overlays name
(``m55_xip``, ``m55_data``, ``m33_data``) in its memory map, and its own
choice of what to give the CM55.

Building and running
********************

The secure CM33 application and the CM55 application:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/infineon/pse84_multicore
   :board: kit_pse84_ai/pse846gps2dbzc4a/m33
   :west-args: --sysbuild
   :goals: build flash

With TF-M:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/infineon/pse84_multicore
   :board: kit_pse84_ai/pse846gps2dbzc4a/m33/ns
   :west-args: --sysbuild
   :goals: build flash

With MCUboot and TF-M, on a board that boots from RRAM (``kit_pse84_eval``
with ``BOOT SW`` off):

.. zephyr-app-commands::
   :zephyr-app: samples/boards/infineon/pse84_multicore
   :board: kit_pse84_eval/pse846gps2dbzc4a/m33/ns
   :west-args: --sysbuild
   :gen-args: -DSB_CONFIG_BOOTLOADER_MCUBOOT=y
   :goals: build flash

Sample output
*************

.. code-block:: console

   [00:00:00.005,000] <inf> cm33/multicore: cm33 up (secure), board kit_pse84_ai/pse846gps2dbzc4a/m33
   [00:00:00.006,000] <inf> cm33/multicore: code runs from external flash, holding pd1 (0)
   [00:00:00.008,000] <inf> cm33/ifx_cm55: cm55 released, boot 1, vectors at 0x60580000
   [00:00:00.125,000] <inf> cm55/multicore: cm55 up, boot 1, board kit_pse84_ai/pse846gps2dbzc4a/m55
   [00:00:01.125,000] <inf> cm55/multicore: cm55 alive 0, led 1
   [00:00:02.075,000] <inf> cm55/multicore: cm55 alive 1, led 0
   [00:00:03.075,000] <inf> cm33/multicore: cm55 asked to be stopped
   [00:00:03.379,000] <inf> cm33/ifx_cm55: cm55 parked (it asked)
   [00:00:03.492,000] <inf> cm33/multicore: cm55 is off (it asked), state 0, starting it again in 3 s
