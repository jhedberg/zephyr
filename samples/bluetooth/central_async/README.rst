.. SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
.. SPDX-License-Identifier: Apache-2.0

.. zephyr:code-sample:: ble_central_async
   :name: Central with asynchronous operations
   :relevant-api: bt_async bt_conn bluetooth

   Scan, connect and disconnect from callbacks that never wait.

Overview
********

This application is a central without a thread of its own. It scans for connectable
devices, connects to one that is close, disconnects it right away, and scans again, as
the :zephyr:code-sample:`ble_central` sample does. After a minute it disables Bluetooth.

Each step is an operation that starts the next one in its completion callback, see
:ref:`bluetooth_async`.

Requirements
************

* A board with Bluetooth LE support

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/bluetooth/central_async
   :board: nrf52dk/nrf52832
   :goals: build flash
   :compact:
