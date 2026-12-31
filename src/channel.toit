// Copyright (C) 2021 Toitware ApS. All rights reserved.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

/**
A one-way communication channel between tasks.
Multiple messages (objects) can be sent, and the capacity indicates how many
  unreceived message it can buffer.

# Inheritance
This class must not be extended.
*/
monitor Channel_:
  /** Constructs a channel with a buffer of the given $capacity. */
  constructor capacity:
    buffer_ = List capacity + 1

  /**
  Sends a message with the $value on the channel.
  This operation may block if the buffer capacity has been reached. In that
    case, this task waits until another task calls $receive.
  If there are tasks blocked waiting for a value (with $receive), then one of
    them is woken up and receives the $value.
  */
  send value:
    if closed_: throw close-error_
    n := 0
    await:
      n = (p_ + 1) % buffer_.size
      closed_ or n != c_
    if closed_: throw close-error_
    buffer_[p_] = value
    p_ = n

  try-send value -> bool:
    if closed_: return false
    n := (p_ + 1) % buffer_.size
    if n == c_: return false
    buffer_[p_] = value
    p_ = n
    return true

  /**
  Receives a message from the channel.
  If no message is ready, blocks until another tasks sends a message through
    $send.
  If multiple tasks are blocked waiting for a new value, then a $send call only
    unblocks one waiting task.
  The order in which waiting tasks are unblocked is unspecified.
  */
  receive:
    await: closed_ or c_ != p_
    if closed_: throw close-error_
    value := buffer_[c_]
    c_ = (c_ + 1) % buffer_.size
    return value

  try-receive:
    if c_ == p_: return null
    value := buffer_[c_]
    c_ = (c_ + 1) % buffer_.size
    return value

  is-empty -> bool:
    return c_ == p_

  close error:
    if closed_: return
    closed_ = true
    close-error_ = error

  buffer_ := ?
  c_ := 0
  p_ := 0
  closed_ := false
  close-error_ := null
