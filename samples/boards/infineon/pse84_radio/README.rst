.. zephyr:code-sample:: pse84_radio
   :name: PSOC Edge E84 radio placement
   :relevant-api: ipc bluetooth wifi_mgmt

   Run Bluetooth and Wi-Fi on either core of a PSOC Edge E84, with one
   shell on the Cortex-M33's console.

Overview
********

The PSOC™ Edge E84 kits have a Bluetooth and Wi-Fi combo chip. Bluetooth is
reached over a UART and Wi-Fi over SDIO, so each can be given to either core
on its own.

This sample is two applications:

* The CM33 application owns the console and its shell, and starts the CM55.
* The CM55 application, in :file:`remote`, has a shell with no terminal and
  logs through the CM33.

Two sysbuild choices place the radios:

.. list-table::
   :header-rows: 1

   * - Choice
     - Options
     - Default
   * - Bluetooth host
     - ``SB_CONFIG_RADIO_BT_ON_CM33``, ``SB_CONFIG_RADIO_BT_ON_CM55``,
       ``SB_CONFIG_RADIO_BT_OFF``
     - CM33
   * - Wi-Fi driver and network stack
     - ``SB_CONFIG_RADIO_WIFI_ON_CM33``, ``SB_CONFIG_RADIO_WIFI_ON_CM55``,
       ``SB_CONFIG_RADIO_WIFI_OFF``
     - CM55

The ``bt`` and ``wifi`` shell commands are typed on the CM33's console
wherever the radio is. A command of a radio in the CM55 application is sent
to that application's shell over the link between the two, and what it
prints comes back with a ``[cm55]`` prefix.

The board target chooses between the secure CM33 application (``m33``) and
TF-M with a non-secure one (``m33/ns``). Without TF-M the CM33 application
gives the CM55 the radio's peripherals in its devicetree: see the
:file:`radio/*_cm55_secure.overlay` files. With TF-M the non-secure world has
them already.

A radio in the CM55 application needs its peripheral clock dividers, which
are in one block that both images then access. The CM55 application does not
own the system clocks, so devicetree gives it the rate each of its
peripheral clock groups is fed with.

Requirements
************

* A :zephyr:board:`kit_pse84_ai`. The sample has overlays for the
  :zephyr:board:`kit_pse84_eval` as well and has not been run on it.
* The radio firmware of ``hal_infineon``:

  .. code-block:: console

     west blobs fetch hal_infineon

Building and Running
********************

Bluetooth on the CM33 and Wi-Fi on the CM55, without TF-M:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/infineon/pse84_radio
   :board: kit_pse84_ai/pse846gps2dbzc4a/m33
   :west-args: --sysbuild
   :goals: build flash
   :compact:

Both radios on the CM55, with TF-M:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/infineon/pse84_radio
   :board: kit_pse84_ai/pse846gps2dbzc4a/m33/ns
   :west-args: --sysbuild
   :gen-args: -DSB_CONFIG_RADIO_BT_ON_CM55=y -DSB_CONFIG_RADIO_WIFI_ON_CM55=y
   :goals: build flash
   :compact:

Sample Output
=============

.. code-block:: console

   <inf> radio: cm33 up (secure), board kit_pse84_ai/pse846gps2dbzc4a/m33
   <inf> radio: bluetooth: cm33, wifi: cm55
   <inf> radio: cm55 start: 0

``bt init``, ``bt scan on`` and ``wifi scan`` then work from the console.

Limitations
***********

* Wi-Fi in the CM33 application does not work yet. Without TF-M the two
  radios together also do not fit the CM33 application's data region.
* The CM55 application takes its random numbers from a test generator, which
  is not fit for secrets. The crypto block is not the CM55's.
* Two registers of the shared clock blocks are written by both images with
  no lock between them.
* The CM55 is started once and not restarted.
