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

The operation stays with the Host until it has completed. A timeout in the
application does not change that, and neither does :c:func:`bt_async_cancel`,
which only asks for an early end. An operation on the stack is therefore only for
a function that waits until it has completed.

Order
*****

An operation that is submitted after a disconnect of the same connection waits until that
has completed, and finds what it has left. A completion comes
before the callbacks for what it leads to that the function names. All operations of a
connection complete before its ``disconnected`` callback, unless another thread submits
them when it has just gone.

Disconnecting
*************

:c:func:`bt_conn_disconnect_async` completes when the connection is down, before the
``disconnected`` callback, or with the reason why it stays up.
:c:func:`bt_conn_disconnect` returns when the disconnect has only been requested, and if
the Controller refuses that, it is only logged.

A cancel of a disconnect that has started does not keep the connection: the operation
completes with ``-EINPROGRESS``, for an application that does not want to wait until a peer
that does not respond is given up.

API Reference
*************

.. doxygengroup:: bt_async

The functions that start an operation are described with the synchronous ones, in
:ref:`bluetooth_connection_mgmt`.
