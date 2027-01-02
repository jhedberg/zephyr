.. SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
.. SPDX-License-Identifier: Apache-2.0

.. _bluetooth_async:

Asynchronous Operations
#######################

Many functions of the Bluetooth Host wait: for a buffer to send something in, or for the response
to a command. Others return at once, and do not tell what has become of what they started. With
:kconfig:option:`CONFIG_BT_ASYNC_API` (experimental), some functions for a connection have an
alternative whose name ends in ``_async``. It starts the operation, never waits, and can be called
from any thread, including the callbacks of the Host:

* :c:func:`bt_gatt_notify_async` and :c:func:`bt_gatt_indicate_async`
* :c:func:`bt_conn_disconnect_async`
* :c:func:`bt_l2cap_chan_send_async`
* the procedures of a GATT client: :c:func:`bt_gatt_exchange_mtu_async`,
  :c:func:`bt_gatt_discover_async`, :c:func:`bt_gatt_read_async`, :c:func:`bt_gatt_write_async`,
  :c:func:`bt_gatt_subscribe_async` and :c:func:`bt_gatt_unsubscribe_async`

The application provides a :c:struct:`bt_async_op` for each operation that is in progress at the
same time. It holds all that the Host needs, so there is no pool to size and no limit on how many
operations can wait. An operation that has been accepted completes exactly once, also when it is
cancelled, when the connection goes, or when Bluetooth is disabled.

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

An error that can be told at once is returned by the call, and no completion follows, for example
because the connection is down. An operation completes with such an error only if the state has
changed after the call. So a completion callback that always submits its operation again does not go
on for ever: the call is refused when there is nothing that can be done.

The callback is invoked like the other callbacks of the Host, see
:ref:`bluetooth_callback_contexts`. It can start the next operation, with the same
:c:struct:`bt_async_op` if it likes. An application with an event loop puts an event into its
message queue there.

Completion callbacks are invoked one at a time. The thread that does so is not part of the API and
may change, and so its priority and its stack. Other callbacks of the Host can be invoked at the
same time in another thread. A completion callback that takes long can hold up the Host, like any
other callback.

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

The operation, and whatever the function documents as borrowed, stays with the Host until the
operation has completed. A timeout in the application does not change that, and neither does
:c:func:`bt_async_cancel`, which only asks for an early end. An operation on the stack is therefore
only for a function that waits until it has completed.

The value of a notification or an indication is borrowed, and so are the parameters of a GATT client
procedure with all that they point to. They belong to the application again when the operation has
completed, except those of a subscription, which stay with the Host until that has ended.

The buffer of an SDU is not borrowed but given away: when :c:func:`bt_l2cap_chan_send_async` has
returned 0, the Host frees it, whatever the result is. When the call has returned an error, the
application still has it.

The memory for the operations of a connection can be freed in its ``disconnected`` callback: all of
them have completed then. A call for the connection returns ``-ENOTCONN`` from the time that the
Host ends them, in every thread.

Notifying and indicating
************************

:c:func:`bt_gatt_notify` and :c:func:`bt_gatt_indicate` wait for a buffer when the peer does not
take what it is sent, for as long as the connection lasts. If the thread holds a mutex that a
callback of the Host takes, the Host waits for that time as well. In a callback or in an item on the
system workqueue they do not wait, but fail if there is no buffer. :c:func:`bt_gatt_notify_async`
and :c:func:`bt_gatt_indicate_async` never wait and do not fail for a lack of buffers, so they can
be called with a mutex held, in a callback or in a work item.

The value stays with the Host until the operation has completed: when the Controller has reported
the notification as completed, or when the peer has confirmed the indication. An application that
has more data than the connection can take gets its pace from that. It has as many operations as
notifications that are to be on their way, and submits each again when it completes. When the
connection has gone, or the peer has unsubscribed, the call is refused, and tells so.

The :zephyr:code-sample:`ble_peripheral_async` sample is a sensor, for which only the newest value
counts. It has one operation for each peer. If that is still in progress when there is a new value,
the peer has not taken the old one, and it is cancelled:

.. literalinclude:: ../../../../../samples/bluetooth/peripheral_async/src/main.c
   :language: c
   :start-at: static void notify_peer(
   :end-before: static void notify_done(

The completion callback sends the new value, if the old one was taken back or is not the last one:

.. literalinclude:: ../../../../../samples/bluetooth/peripheral_async/src/main.c
   :language: c
   :start-at: static void notify_done(
   :end-before: static void adv_start(

A peer that is out of range takes nothing until the supervision timeout of its connection is over.
The sample goes on to measure, and to notify other peers, meanwhile.

GATT client procedures
**********************

The operation alone tells the end of a procedure, and the callback in the parameters is only invoked
with data. The synchronous functions invoke it once more, without data, at the end of a discovery or
a read and after a subscribe that has failed. Code that frees something or goes on in that last call
does so in the completion callback instead. Only the end of a subscription is still told with a call
without data, as it can come at any time.

While the callback is invoked with data, the operation still has the parameters. The next procedure
can use them in the completion callback. After a write in several parts, set the data, the length
and the offset again.

Disconnecting
*************

:c:func:`bt_conn_disconnect` returns when the Host has asked the Controller to disconnect.
:c:func:`bt_conn_disconnect_async` completes when the connection is down, before the
``disconnected`` callback, or with the reason why it stays up. It does not wait for the other
operations of the connection, which complete with ``-ENOTCONN`` if the disconnect is first. What the
peer is to get before that is waited for, and the disconnect submitted in the completion callback.

An operation that is submitted after a disconnect of the same connection waits until that has
completed, and is refused with ``-ENOTCONN`` once the disconnect has started.

It also ends an attempt of :c:func:`bt_conn_le_create` or :c:func:`bt_conn_le_create_synced` to
connect. The ``connected`` callback with an error follows then, or, if the peer was faster, the
connection comes up and is disconnected.

A cancel of a disconnect that has started does not keep the connection: the operation completes with
``-EINPROGRESS``, for an application that does not want to wait until a peer that does not respond
is given up.

The end
*******

:c:func:`bt_disable` ends all operations, and the connections, which the ``disconnected`` callback
is told as well. When it returns in a thread of the application, every completion callback has
returned. What a callback submits meanwhile is refused with ``-EHOSTDOWN``.

The Host takes the Controller for lost when a command has had no response for ten seconds. All
operations complete with ``-EHOSTDOWN`` then, and what is submitted later is refused with it. Trying
again does not help: only :c:func:`bt_disable` and :c:func:`bt_enable` do. They wait, so a thread of
the application calls them.

API Reference
*************

.. doxygengroup:: bt_async

.. doxygengroup:: bt_gatt_client_async

.. doxygengroup:: bt_gatt_server_async

:c:func:`bt_conn_disconnect_async` is described with the synchronous functions, in
:ref:`bluetooth_connection_mgmt`.
