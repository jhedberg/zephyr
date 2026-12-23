.. SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
.. SPDX-License-Identifier: Apache-2.0

.. _bluetooth_async:

Asynchronous Operations
#######################

Most functions of the Bluetooth Host that send a command to the Controller or a
request to the peer wait: for the response, or for a buffer to send it in. With
:kconfig:option:`CONFIG_BT_ASYNC_API` (experimental), some of them have an
alternative whose name ends in ``_async``. It starts the operation, never waits,
and can be called from any thread, including the callbacks of the Host.

An alternative that is not about another object, such as a connection or an advertising set,
takes the Controller as its first argument. :c:macro:`BT_DEV_DEFAULT` is the one that the
functions without that argument use.

The application provides a :c:struct:`bt_async_op` for each operation that is in
progress at the same time. It holds all that the Host needs, so there is no pool
to size and no limit on how many operations can wait. An operation that has been
accepted completes exactly once, also when it is cancelled, when the connection
goes, or when Bluetooth is disabled.

The application is told of that by a completion callback, or waits for it in a thread. With a
completion callback:

.. code-block:: c

   static void disconnect_done(struct bt_async_op *op, int result)
   {
           if (result == 0) {
                   /* The connection is down */
           }
   }

   static BT_ASYNC_OP_DEFINE(op, disconnect_done);

   err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op);

The callback is invoked like the other callbacks of the Host, see
:ref:`bluetooth_callback_contexts`. It can start the next operation, with the same
:c:struct:`bt_async_op` if it likes. An application with an event loop puts an
event into its message queue there.

Completion callbacks are invoked one at a time. The thread that does so is not part of the
API and may change, and so its priority and its stack. The Host can go on with other work
while the callback runs.

With :c:macro:`BT_ASYNC_WAITABLE` in place of the callback, a thread waits for the operation:

.. code-block:: c

   static BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);

   err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op);
   if (err == 0) {
           (void)bt_async_wait(&op, K_FOREVER, &result);
   }

Only a thread of the application waits. A callback of the Host, or a work item on the system
workqueue, can hold up what the operation needs to complete.

A :c:struct:`bt_async_poll_op` is an operation for a thread that waits with :c:func:`k_poll`, for
several operations or for other objects at the same time:

.. code-block:: c

   static BT_ASYNC_POLL_OP_DEFINE(poll_op);

   err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &poll_op.op);
   if (err == 0) {
           struct k_poll_event events[] = {
                   BT_ASYNC_POLL_EVENT_INITIALIZER(&poll_op),
                   K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_MSGQ_DATA_AVAILABLE,
                                            K_POLL_MODE_NOTIFY_ONLY, &msgq),
           };

           (void)k_poll(events, ARRAY_SIZE(events), K_FOREVER);
           if (bt_async_poll_result(&poll_op, &result) == 0) {
                   /* The operation has completed */
           }
   }

A thread that sleeps in an object of its own, such as a message queue, uses an operation with a
completion callback, which wakes it through that object.

Memory
******

The operation, and whatever the function documents as borrowed, stays with the
Host until the operation has completed. A timeout in the application does not
change that, and neither does :c:func:`bt_async_cancel`, which only asks for an
early end. An operation on the stack is therefore only for a function that waits
until it has completed.

What the parameters of a GATT procedure point to is borrowed as well. Macros such as
:c:macro:`BT_UUID_HRS` make a UUID that is gone when the function returns that uses them:
use a static :c:struct:`bt_uuid_16` instead.

Order
*****

An operation that is submitted after a disconnect of the same connection waits until that
has completed. Others for one connection can be in progress at the same time, and which of
them wait for each other is not part of the API, unless the functions say so. What is to come
after the completion of one, such as a disconnect after the last data, is submitted then. A
completion comes before the callbacks for what it leads to that the
function names, such as the ``connected`` callback. All operations of a connection
complete before its ``disconnected`` callback, unless another thread submits them when it
has just gone.

The operations that scan, advertise and create connections depend on each other: a
Controller may not be able to initiate while it scans, and an advertiser and a
scanner can share an address. They are carried out one at a time for each
Controller. A central can therefore submit two operations in the callback for a
report, without waiting for the first one:

.. code-block:: c

   err = bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op);
   if (err == 0) {
           err = bt_conn_le_connect_async(BT_DEV_DEFAULT, info->addr, BT_CONN_LE_CREATE_CONN,
                                          BT_LE_CONN_PARAM_DEFAULT, &conn, &connect_op);
   }

The result of each operation is what the synchronous function would have returned if it had
been called when the operations before it had completed.

Connecting and disconnecting
****************************

:c:func:`bt_conn_le_connect_async` completes when the connection is up, and
:c:func:`bt_conn_disconnect_async` when it is down, each before the callback that tells of
it, or with the reason why it is not. :c:func:`bt_conn_le_create` and
:c:func:`bt_conn_disconnect` return when that has only been started.

An attempt to connect is given up with :c:func:`bt_async_cancel`. A cancel of a
disconnect that has started does not keep the connection: the operation completes with
``-EINPROGRESS``, for an application that does not want to wait until a peer that does
not respond is given up.

Synchronous functions
*********************

A synchronous function does not wait for operations that were submitted before it, and can
get ahead of those that have not started. It is refused with ``-EBUSY`` if it would get into
the middle of one that is being carried out. That also holds in the callbacks of the Host, as
it goes on to invoke them while the Controller handles the commands of an operation. It is
simplest to use either the synchronous or the asynchronous functions for scanning,
advertising and connecting.

An attempt to connect that was given up ends with an event of the Controller. With
:kconfig:option:`CONFIG_BT_ASYNC_API`, :c:func:`bt_conn_le_create` and
:c:func:`bt_conn_le_create_synced` return ``-EALREADY`` until the Controller has told that, also in
an application that only uses synchronous functions.

API Reference
*************

.. doxygengroup:: bt_async

.. doxygengroup:: bt_gatt_client_async

The functions that scan, advertise and create connections are described with the
synchronous ones, in :ref:`bt_gap` and :ref:`bluetooth_connection_mgmt`.
