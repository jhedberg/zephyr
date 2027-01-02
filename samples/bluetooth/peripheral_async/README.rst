.. SPDX-FileCopyrightText: Copyright (c) 2027 Silicon Laboratories Inc.
.. SPDX-License-Identifier: Apache-2.0

.. zephyr:code-sample:: ble_peripheral_async
   :name: Peripheral with asynchronous notifications
   :relevant-api: bt_async bt_gatt_server_async bluetooth

   Notify the values of a sensor without waiting for any peer.

Overview
********

This application is a temperature sensor with simulated values. A work item measures ten
times in a second, and notifies each peer that has subscribed of the new value.

It never waits for a peer that does not take the notifications, for example because it has
gone out of range. The other peer gets its values meanwhile. When the slow one can be reached
again, it gets the newest value, and not those that it has missed: a value that has not been
sent is taken back when there is a newer one. :ref:`bluetooth_async` goes through the code.

Requirements
************

* A board with Bluetooth LE support
* One or two devices that connect and subscribe to the Temperature characteristic of the
  Environmental Sensing Service, such as phones with a generic Bluetooth LE application

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/bluetooth/peripheral_async
   :board: nrf52dk/nrf52832
   :goals: build flash
   :compact:
