.. SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
.. SPDX-License-Identifier: Apache-2.0

.. zephyr:code-sample:: ble_central_async
   :name: Central with asynchronous operations
   :relevant-api: bt_async bt_conn bt_gatt_client_async bluetooth

   Collect measurements of a heart rate sensor from callbacks that never wait.

Overview
********

This application is a central without a thread of its own. It scans for a heart rate
sensor, connects to it, encrypts the connection, discovers the Heart Rate Service,
subscribes to the measurements and resets the "Energy Expended" value. When the
connection is lost, it scans again. After a minute it disables Bluetooth.

If the Controller stops responding, no operation succeeds any more. The main thread, which
has nothing else to do, then disables and enables Bluetooth, and the application starts again.
The identity is stored for that.

The two devices pair in each connection and keep no bond. So the application also works with a
sensor that does not store bonds and has been reset, such as the one below.

Each step starts the next one in its completion callback, with the same operation. The
steps that can last for longer than the application wants have a limit: a timeout for
connecting, and a work item for what comes after that. :ref:`bluetooth_async` goes
through the code.

Requirements
************

* A board with Bluetooth LE support
* A heart rate sensor, such as a board with the :zephyr:code-sample:`ble_peripheral_hr`
  sample. That does not support the reset of the "Energy Expended" value: it responds with
  an error, which the application prints.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/bluetooth/central_async
   :board: nrf52dk/nrf52832
   :goals: build flash
   :compact:
