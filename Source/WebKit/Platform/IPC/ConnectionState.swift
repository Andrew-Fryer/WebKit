// Copyright (C) 2010-2016 Apple Inc. All rights reserved.
// Copyright (C) 2010-2018 Apple Inc. All rights reserved.
// Copyright (C) 2010 Nokia Corporation and/or its subsidiary(-ies)
// Portions Copyright (c) 2010 Motorola Mobility, Inc. All rights reserved.
// Copyright (C) 2017 Sony Interactive Entertainment Inc.
// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

#if canImport(Darwin)
import Foundation
#elseif canImport(Glibc)
internal import Glibc
#endif
import Synchronization
import WebKit_Platform_IPC

// What processIncomingMessage decided for the message with its locks held, acted on once both are released.
private enum IncomingMessageAction: Sendable {
    // Nothing more to do.
    case handled
    // Invalid: the client is told.
    case invalidMessage
    // An async reply or cancel for an invalid destination: the client is told.
    case invalidAsyncReplyDestination
    // An async reply or cancel whose handler, registered with a dispatcher, was taken: it is called.
    case asyncReplyWithDispatcher
    // A sync reply, for its pending sync request.
    case processSyncReply
    // Queued, or for no one: dispatch the work for the main run loop, if any.
    case dispatch(mainRunLoopWork: IPC.IncomingMessageWork?)
    // Taken by the waiter, or queued while it waits: wake it, then dispatch the work for the main run loop, if any.
    case wakeAndDispatch(waiter: SharedMachSemaphore, mainRunLoopWork: IPC.IncomingMessageWork?)

    @inline(always)
    init(waking waiter: SharedMachSemaphore?, mainRunLoopWork: IPC.IncomingMessageWork?) {
        if let waiter {
            self = .wakeAndDispatch(waiter: waiter, mainRunLoopWork: mainRunLoopWork)
        } else {
            self = .dispatch(mainRunLoopWork: mainRunLoopWork)
        }
    }
}

// What processIncomingMessage needs to know of its connection, which does not change once the connection is open.
private struct ReceivingConnection {
    let dispatcherIsMainRunLoop: Bool
}

// What processIncomingMessage needs to know of a received message that no receive queue took.
private struct IncomingMessageTraits {
    let isSyncMessage: Bool
    let isSyncReply: Bool
    let hasValidAsyncReplyDestination: Bool
    let isDisallowedWhileWaitingForSyncReply: Bool
    let dispatchWhenWaitingForSyncReply: IPC.ShouldDispatchWhenWaitingForSyncReply
    let maintainsOrderingWithAsyncMessages: Bool

    init?(_ header: IPC.DecoderHeader, _ message: borrowing ReceivedDecoder) {
        // The lock is held by incomingMessageAction, the only caller, before the message is queued, so its
        // ReceivedDecoder is the decoder's one Swift owner.
        guard unsafe message.decoder.isValid() else { // U5(incoming messages lock): held
            return nil
        }
        let name = header.messageName
        isSyncMessage = IPC.messageIsSync(name)
        isSyncReply = name == .SyncMessageReply || name == .CancelSyncMessageReply
        hasValidAsyncReplyDestination = header.destinationIsValidIdentifier
        dispatchWhenWaitingForSyncReply = header.shouldDispatchMessageWhenWaitingForSyncReply
        maintainsOrderingWithAsyncMessages = header.shouldMaintainOrderingWithAsyncMessages
        isDisallowedWhileWaitingForSyncReply =
            (dispatchWhenWaitingForSyncReply == .YesDuringUnboundedIPC && !IPC.messageAllowedWhenWaitingForUnboundedSyncReply(name))
            || (dispatchWhenWaitingForSyncReply == .Yes && !message.decoder.isAllowedWhenWaitingForSyncReply())
    }
}

// What waitForMessage's search of the incoming messages found.
private enum IncomingMessageSearch: Sendable {
    // The waited-for message was queued, and is taken.
    case found
    case notFound(hasSyncMessage: Bool, syncState: SyncMessageState?)
}

private enum WaitForMessageStart: Sendable {
    case found
    case wait(SharedMachSemaphore, SyncMessageState)
    case failed(IPC.Error)
}

private enum WaitForMessageStep: Sendable {
    case found
    case wait
    case failed(IPC.Error)
}

private enum SyncReplyStep: Sendable {
    case reply(UInt64?)
    case wait
    case closed
}

// What the dispatcher's thread did with a message, with the incoming messages lock held: dispatchMessageLocked runs
// on the message it takes, unless the caller must reschedule first.
private enum LockedDispatchStep: Sendable {
    // No message was queued.
    case empty
    // Taken; dispatchMessageLocked runs on it after the caller reschedules.
    case taken
    // Taken, and given to a receive queue or dropped because the connection has no SyncMessageState.
    case handled
    // Taken, for the dispatcher to dispatch once the lock is released.
    case dispatch
}

// Without a name, the wait is for any async reply, or reply cancel, whose handler can dispatch out of order:
// `canDispatchOutOfOrder` looks the handler of a destination up, with the incoming messages lock held.
private func isWaitedForMessage(
    _ name: IPC.MessageName?,
    _ destinationID: UInt64,
    _ header: IPC.DecoderHeader,
    canDispatchOutOfOrder: (UInt64) -> Bool
) -> Bool {
    guard let name else {
        return isAsyncReplyThatCanDispatchOutOfOrder(header, canDispatchOutOfOrder)
    }
    guard header.destinationID == destinationID else {
        return false
    }
    if header.messageName == name {
        return true
    }
    return header.messageName == .CancelAsyncReply && IPC.messageIsReplyToAsyncWithReply(name)
}

private func isAsyncReplyThatCanDispatchOutOfOrder(
    _ header: IPC.DecoderHeader,
    _ canDispatchOutOfOrder: (UInt64) -> Bool
) -> Bool {
    guard IPC.messageIsReplyToAsyncWithReply(header.messageName) || header.messageName == .CancelAsyncReply else {
        return false
    }
    guard header.destinationIsValidIdentifier else {
        return false
    }
    return canDispatchOutOfOrder(header.destinationID)
}

/// A waitForMessage in progress.
struct ActiveWait: Sendable {
    /// Nil for any async reply that can dispatch out of order.
    let messageName: IPC.MessageName?
    let destinationID: UInt64
    let interruptsIfSyncMessageArrives: Bool
    let dispatchesIncomingSyncMessagesWhileWaiting: Bool
    var interrupted = false
}

/// The state behind the connection's wait-for-message lock; WaitForMessageLock names the threads that reach it.
///
/// The slot's decoder moves only by swap. The semaphore is kept until the connection is destroyed.
struct WaitForMessageState: ~Copyable {
    var active: ActiveWait?
    var shouldWaitForMessages = true
    var semaphore: SharedMachSemaphore?
    private var slot = ReceivedDecoder()

    init() {
    }

    var hasMessage: Bool { !slot.isNull() }

    /// Fills the empty slot from `decoder`, leaving it null.
    mutating func fill(from decoder: inout ReceivedDecoder) {
        precondition(active != nil && slot.isNull())
        swap(&slot, &decoder)
    }

    /// Ends the wait, and moves the slot into `decoder`, which must be null.
    mutating func finish(into decoder: inout ReceivedDecoder) {
        precondition(decoder.isNull())
        active = nil
        swap(&slot, &decoder)
    }
}

@available(*, unavailable)
extension WaitForMessageState: Sendable {
}

/// The connection's receive queues, and the receiver names and destinations of the messages each takes.
private struct ReceiveQueues {
    private struct DestinationKey: Hashable {
        let receiverName: UInt8
        let destinationID: UInt64

        init(_ receiverName: IPC.ReceiverName, _ destinationID: UInt64) {
            self.receiverName = receiverName.rawValue
            self.destinationID = destinationID
        }
    }

    private var anyDestinationQueues: [(receiverName: IPC.ReceiverName, queue: IPC.RefCountedMessageReceiveQueue)] = []
    private var destinationQueues: [DestinationKey: IPC.RefCountedMessageReceiveQueue] = [:]
    private(set) var anyReceiverQueue: IPC.RefCountedMessageReceiveQueue?

    var isEmpty: Bool {
        anyReceiverQueue == nil && anyDestinationQueues.isEmpty && destinationQueues.isEmpty
    }

    /// The queue of a valid message to `receiverName` and `destinationID`: its receiver's for any destination, before
    /// its receiver's for that destination.
    @inline(always)
    func queue(_ receiverName: IPC.ReceiverName, _ destinationID: UInt64) -> IPC.RefCountedMessageReceiveQueue? {
        if let queue = anyDestinationQueues.first(where: { $0.receiverName == receiverName })?.queue {
            return queue
        }
        return destinationQueues.isEmpty ? nil : destinationQueues[DestinationKey(receiverName, destinationID)]
    }

    /// Adds the queue for the messages that `receiverMatcher` matches; for a receiver that has one, the first is kept,
    /// and the queue for any receiver replaces the one before.
    mutating func add(_ queue: IPC.RefCountedMessageReceiveQueue, _ receiverMatcher: IPC.ReceiverMatcher) {
        guard let receiverName = Optional(fromCxx: receiverMatcher.receiverName) else {
            assert(anyReceiverQueue == nil)
            anyReceiverQueue = queue
            return
        }
        guard let destinationID = Optional(fromCxx: receiverMatcher.destinationID) else {
            let isNew = !anyDestinationQueues.contains { $0.receiverName == receiverName }
            assert(isNew)
            if isNew {
                anyDestinationQueues.append((receiverName, queue))
            }
            return
        }
        let key = DestinationKey(receiverName, UInt64(destinationID))
        let isNew = destinationQueues[key] == nil
        assert(isNew)
        if isNew {
            destinationQueues[key] = queue
        }
    }

    mutating func remove(_ receiverMatcher: IPC.ReceiverMatcher) {
        guard let receiverName = Optional(fromCxx: receiverMatcher.receiverName) else {
            assert(anyReceiverQueue != nil)
            anyReceiverQueue = nil
            return
        }
        guard let destinationID = Optional(fromCxx: receiverMatcher.destinationID) else {
            let index = anyDestinationQueues.firstIndex { $0.receiverName == receiverName }
            assert(index != nil)
            if let index {
                anyDestinationQueues.remove(at: index)
            }
            return
        }
        let removed = destinationQueues.removeValue(forKey: DestinationKey(receiverName, UInt64(destinationID)))
        assert(removed != nil)
    }
}

/// The state behind the connection's incoming messages lock; IncomingMessagesLock names the threads that reach it.
///
/// A decoder leaves the messages only by swap with a null one.
struct IncomingMessagesState: ~Copyable {
    var messages = MessageRing<ReceivedDecoder>(capacity: 16)
    var syncState: SyncMessageState?
    fileprivate var receiveQueues = ReceiveQueues()
    /// Nil unless throttling was enabled, before the connection opened.
    var throttlingLevel: UInt8?
    /// Set once the remote process's termination was requested; no message is queued after it.
    var didRequestProcessTermination = false

    init() {
    }

    /// The number of the `totalMessages` pending messages that dispatchIncomingMessages dispatches before yielding.
    ///
    /// It moves the throttling level up or down by one. Throttling must be enabled.
    @inline(always)
    mutating func numberOfMessagesToProcess(_ totalMessages: Int) -> Int {
        // Never dispatch more than 600 messages without returning to the run loop, we can go as low as 60 with maximum throttling level.
        let maxIncomingMessagesDispatchingBatchSize = 600
        let maxThrottlingLevel: UInt8 = 9

        guard let level = throttlingLevel else {
            preconditionFailure("throttling is not enabled")
        }
        let batchSize = maxIncomingMessagesDispatchingBatchSize / (Int(level) + 1)

        if totalMessages > maxIncomingMessagesDispatchingBatchSize {
            // The C++'s `uint8_t` narrowing wraps 256 to 0, not on purpose: the level is at most 9, so it cannot reach 255.
            throttlingLevel = min(level &+ 1, maxThrottlingLevel)
        } else if level != 0 {
            throttlingLevel = level - 1
        }

        return min(totalMessages, batchSize)
    }
}

@available(*, unavailable)
extension IncomingMessagesState: Sendable {
}

/// A sync request waiting for its reply.
///
/// A null reply decoder is no reply yet.
struct PendingSyncReply: ~Copyable {
    let syncRequestID: UInt64
    var replyDecoder = ReceivedDecoder()
    var identifierOfLastMessageToDispatchBeforeSyncReply: UInt64?

    init(syncRequestID: UInt64) {
        self.syncRequestID = syncRequestID
    }
}

/// The state behind the connection's sync reply lock; SyncReplyLock names the threads that reach it.
///
/// A reply decoder moves only by swap.
struct SyncReplyState: ~Copyable {
    var pendingSyncReplies = UniqueArray<PendingSyncReply>(capacity: 4)
    var shouldWaitForSyncReplies = true

    init() {
    }
}

@available(*, unavailable)
extension SyncReplyState: Sendable {
}

/// A connection's key into AsyncReplyHandlers, which only this file makes.
///
/// It holds the slot's generation, the slot and the stripe, and AsyncReplyHandlers never issues it again.
struct AsyncReplyHandlersOwner: ~Copyable {
    private let key: UInt64

    fileprivate init(_ key: UInt64) {
        self.key = key
    }

    var identifier: UInt64 { key }
}

/// The state of one IPC::Connection: its incoming messages, its wait for a message, its pending sync replies, its
/// dispatcher's SyncMessageState, and on Cocoa its outgoing messages and send port.
///
/// Held by the Connection from its constructor to its destructor. No reference to a connection is dropped with a lock
/// held: each entry borrows its C++ caller's. Its connection's async reply handlers are in AsyncReplyHandlers, under the
/// key AsyncReplyHandlers issued for it, until its destructor.
///
/// Each entry takes an IPC::ConnectionStateKey, which only IPC::Connection can make, so only its C++ calls them.
///
/// Lock order: wait-for-message, then incoming messages, then SyncMessageState; sync reply, then incoming messages,
/// then SyncMessageState; incoming messages, then the connection's async reply handlers stripe lock (a leaf). The send
/// lock nests no other and is nested in none, and the wait-for-message and sync reply locks never nest.
@_expose(Cxx)
final class ConnectionState: Sendable {
    private let waitForMessage = WaitForMessageLock()
    private let incoming = IncomingMessagesLock()
    private let syncReply = SyncReplyLock()
    #if canImport(Darwin)
    // The Mach send state. The other platforms send in C++ (Connection::platformSendOutgoingMessage).
    private let send: ConnectionSendLock
    #endif
    private let asyncReplyHandlersOwner: AsyncReplyHandlersOwner
    private let syncStateBinding = SyncStateBinding()

    private init(_ key: IPC.ConnectionStateKey) {
        #if canImport(Darwin)
        send = ConnectionSendLock(key)
        #endif
        asyncReplyHandlersOwner = AsyncReplyHandlersOwner(AsyncReplyHandlers.shared.issueOwnerKey())
    }

    /// Drops the async reply handlers left, on the thread that destroys the connection.
    deinit {
        AsyncReplyHandlers.shared.removeOwner(asyncReplyHandlersOwner)
    }

    static func create(_ key: IPC.ConnectionStateKey) -> ConnectionState {
        ConnectionState(key)
    }

    /// The key of the connection's async reply handlers, which the Connection constructor reads once.
    @used
    func asyncReplyHandlersOwnerKey(_ key: IPC.ConnectionStateKey) -> UInt64 {
        asyncReplyHandlersOwner.identifier
    }

    /// Binds the connection to its dispatcher's SyncMessageState.
    ///
    /// On the thread that opens it, before it receives.
    @used
    func open(_ key: IPC.ConnectionStateKey, _ dispatcher: consuming IPC.SyncMessageStateDispatcher) {
        let syncState = SyncMessageState.getOrCreate(dispatcher)
        incoming.withLock { incoming in
            syncState.bind(syncStateBinding)
            incoming.syncState = syncState
        }
    }

    /// Drops the SyncMessageState with the incoming messages lock held, on the dispatcher's thread.
    @used
    func invalidate(_ key: IPC.ConnectionStateKey) {
        incoming.withLock { $0.syncState = nil }
    }

    /// Dispatches the call to the connection's client on the dispatcher if the connection is open; any thread.
    ///
    /// The call is dispatched with the incoming messages lock held.
    fileprivate func dispatchToClient(
        _ connection: IPC.Connection,
        _ call: IPC.ClientCall,
        _ messageName: IPC.MessageName,
        _ indicesOfObjectsFailingDecoding: consuming IPC.IndicesOfObjectsFailingDecoding
    ) {
        var pendingIndices = Optional(indicesOfObjectsFailingDecoding)
        incoming.withLock { incoming in
            if incoming.syncState != nil, let indices = pendingIndices.take() {
                dispatchClientHop(connection, call, messageName, indices)
            }
        }
    }

    // Has the dispatcher request the termination of the remote process, with the incoming messages lock held.
    @inline(never)
    private func requestRemoteProcessTermination() {
        dispatchClientHop(IPC.Connection.caller(), .RequestRemoteProcessTermination, .Invalid, IPC.IndicesOfObjectsFailingDecoding())
    }

    private func dispatchClientHop(
        _ connection: IPC.Connection,
        _ call: IPC.ClientCall,
        _ messageName: IPC.MessageName,
        _ indicesOfObjectsFailingDecoding: consuming IPC.IndicesOfObjectsFailingDecoding
    ) {
        connection.dispatchClientHop(call, messageName, indicesOfObjectsFailingDecoding) // U6(client hop): by value, holding no reference
    }

    /// Calls the connection's async reply handlers as cancelled, on the thread that invalidates or destroys it.
    @used
    func cancelAsyncReplyHandlers(_ key: IPC.ConnectionStateKey) {
        AsyncReplyHandlers.shared.cancelAll(asyncReplyHandlersOwner)
    }

    // Gives the message to `queueIfValid` if it is valid, or else to `queue`, with the incoming messages lock held.
    @inline(always)
    private func enqueue(
        _ message: inout ReceivedDecoder,
        _ queueIfValid: IPC.RefCountedMessageReceiveQueue?,
        _ queue: IPC.RefCountedMessageReceiveQueue?
    ) -> Bool {
        // Taken out first, so that Swift adds no reference of its own around the call.
        let decoder = message.take()
        let isEnqueued = unsafe IPC.Connection.callerEnqueueToReceiveQueueLocked( // U5(incoming messages lock): held
            decoder,
            queueIfValid,
            queue
        )
        if !isEnqueued {
            message = ReceivedDecoder(consume decoder)
        }
        return isEnqueued
    }

    @inline(always)
    private func enqueueToReceiveQueue(
        _ message: inout ReceivedDecoder,
        _ receiverName: IPC.ReceiverName,
        _ destinationID: UInt64,
        _ incoming: inout IncomingMessagesState
    ) -> Bool {
        let queueIfValid = incoming.receiveQueues.queue(receiverName, destinationID)
        guard queueIfValid != nil || incoming.receiveQueues.anyReceiverQueue != nil else {
            return false
        }
        return enqueue(&message, queueIfValid, incoming.receiveQueues.anyReceiverQueue)
    }

    /// Receives a message on the connection queue (or, for a test's unwrapped message, the dispatcher's thread).
    ///
    /// Of the C++ this calls, callerEnqueueToReceiveQueueLocked keeps the decoder, as a receive queue's reference,
    /// as does the only handler run inline, an async reply handler with a dispatcher, after both locks are released.
    ///
    /// `receivingConnection` is the connection the message arrived on, borrowed for the call.
    @used
    func processIncomingMessage(
        _ key: IPC.ConnectionStateKey,
        _ decoder: IPC.Decoder,
        _ receiverName: IPC.ReceiverName,
        _ isAsyncReplyOrCancel: Bool,
        dispatcherIsMainRunLoop: Bool,
        receivingConnection: borrowing IPC.Connection?
    ) {
        assert(receiverName != .Invalid)
        let connection = ReceivingConnection(dispatcherIsMainRunLoop: dispatcherIsMainRunLoop)
        var message = ReceivedDecoder(decoder)
        let header = message.header()
        // FIXME: These are practically the same mutex, so maybe they could be merged.
        let action = waitForMessage.withLock { wait -> IncomingMessageAction in
            incoming.withLock { incoming -> IncomingMessageAction in
                incomingMessageAction(connection, &message, header, receiverName, isAsyncReplyOrCancel, &wait, &incoming)
            }
        }
        switch consume action {
        case .handled:
            return
        case .invalidMessage:
            dispatchDidReceiveInvalidMessage(message)
        case .invalidAsyncReplyDestination:
            #if ENABLE_IPC_TESTING_API
            // Don't terminate WebContent sender for IPC Testing
            if IPC.Connection.caller().ignoreInvalidMessageForTesting() {
                return
            }
            #endif
            dispatchDidReceiveInvalidMessage(message)
        case .asyncReplyWithDispatcher:
            callTakenAsyncReplyHandler(receivingConnection, message, header)
        case .processSyncReply:
            processIncomingSyncReply(&message)
        case .dispatch(let mainRunLoopWork):
            if let mainRunLoopWork {
                IPC.Connection.callerDispatchIncomingMessageWork(mainRunLoopWork)
            }
        case .wakeAndDispatch(let waiter, let mainRunLoopWork):
            waiter.signal()
            if let mainRunLoopWork {
                IPC.Connection.callerDispatchIncomingMessageWork(mainRunLoopWork)
            }
        }
    }

    @inline(never)
    private func dispatchDidReceiveInvalidMessage(_ message: borrowing ReceivedDecoder) {
        IPC.Connection.caller().dispatchDidReceiveInvalidMessage(message.decoder)
    }

    @inline(never)
    private func callTakenAsyncReplyHandler(
        _ connection: borrowing IPC.Connection?,
        _ message: borrowing ReceivedDecoder,
        _ header: IPC.DecoderHeader
    ) {
        // A CancelAsyncReply for a dispatcher-registered reply handler is handled here so that the cancellation runs
        // on the registered dispatcher.
        // Invoking with a null decoder runs the handler with the default ("cancelled") reply arguments.
        let replyDecoder = header.messageName == .CancelAsyncReply ? nil : message.decoder
        _ = AsyncReplyHandlers.shared.callHandler(
            asyncReplyHandlersOwner,
            .taken,
            header.destinationID,
            connection,
            replyDecoder
        )
    }

    // processIncomingMessage with its wait-for-message and incoming messages locks held: gives the message to a receive
    // queue, the waiter, the SyncMessageState or the incoming messages, and dispatches the work for a dispatcher that
    // is not the main run loop.
    @inline(always)
    private func incomingMessageAction(
        _ connection: ReceivingConnection,
        _ message: inout ReceivedDecoder,
        _ header: IPC.DecoderHeader,
        _ receiverName: IPC.ReceiverName,
        _ isAsyncReplyOrCancel: Bool,
        _ wait: inout WaitForMessageState,
        _ incoming: inout IncomingMessagesState
    ) -> IncomingMessageAction {
        if enqueueToReceiveQueue(&message, receiverName, header.destinationID, &incoming) {
            return .handled
        }
        guard let traits = IncomingMessageTraits(header, message) else {
            // If the message is invalid, we could send back a SyncMessageError. In case the message
            // would need a reply, we do not cancel it as we don't know the destination to cancel it
            // with. Currently ther is no use-case to handle invalid messages.
            return .invalidMessage
        }
        if traits.isSyncReply {
            return .processSyncReply
        }
        guard let syncState = incoming.syncState else {
            return .handled
        }
        if isAsyncReplyOrCancel {
            // Disallow async replies and async reply cancels with invalid destinationIDs to be sent
            guard traits.hasValidAsyncReplyDestination else {
                return .invalidAsyncReplyDestination
            }
            if AsyncReplyHandlers.shared.takeHandlerToCall(asyncReplyHandlersOwner, .withDispatcher, header.destinationID) {
                return .asyncReplyWithDispatcher
            }
            // Fallback to default case, error handling will be performed in dispatchMessage().
        }
        if traits.isSyncMessage {
            IPC.Connection.callerDispatchIncomingSyncMessageCallbacks()
        }

        // Check if we're waiting for this message, or if we need to interrupt waiting due to an incoming sync message.
        if let active = wait.active, !wait.hasMessage {
            if isWaitedForMessage(
                active.messageName,
                active.destinationID,
                header,
                canDispatchOutOfOrder: { AsyncReplyHandlers.shared.canDispatchOutOfOrder(asyncReplyHandlersOwner, $0) }
            ) {
                wait.fill(from: &message)
                return IncomingMessageAction(waking: wait.semaphore, mainRunLoopWork: nil)
            }
            if active.dispatchesIncomingSyncMessagesWhileWaiting && traits.isSyncMessage {
                let queued = syncState.processIncomingMessage(
                    syncStateBinding,
                    &message,
                    traits.dispatchWhenWaitingForSyncReply,
                    maintainsOrderingWithAsyncMessages: traits.maintainsOrderingWithAsyncMessages,
                    &incoming
                )
                if queued != .notQueued {
                    return incomingMessageAction(connection, dispatching: nil, queued, syncState, waking: wait.semaphore)
                }
            }
            if active.interruptsIfSyncMessageArrives && traits.isSyncMessage {
                wait.active?.interrupted = true
                let work = enqueueIncomingMessage(connection, &message, &incoming)
                return incomingMessageAction(connection, dispatching: work, .notQueued, syncState, waking: wait.semaphore)
            }
        }

        precondition(!traits.isDisallowedWhileWaitingForSyncReply)
        // Check if this is a sync message or if it's a message that should be dispatched even when waiting for
        // a sync reply. If it is, and we're waiting for a sync reply this message needs to be dispatched.
        // If we don't we'll end up with a deadlock where both sync message senders are stuck waiting for a reply.
        let queued = syncState.processIncomingMessage(
            syncStateBinding,
            &message,
            traits.dispatchWhenWaitingForSyncReply,
            maintainsOrderingWithAsyncMessages: traits.maintainsOrderingWithAsyncMessages,
            &incoming
        )
        let work = queued == .notQueued ? enqueueIncomingMessage(connection, &message, &incoming) : nil
        return incomingMessageAction(connection, dispatching: work, queued, syncState, waking: nil)
    }

    // The end of incomingMessageAction, with both locks still held: dispatches the work for a dispatcher that is not the
    // main run loop, and wakes the client run loop for a message the SyncMessageState queued. The main run loop's work
    // and the waiter's wake-up wait for the locks to be released.
    @inline(always)
    private func incomingMessageAction(
        _ connection: ReceivingConnection,
        dispatching work: IPC.IncomingMessageWork?,
        _ queued: SyncMessageQueueResult,
        _ syncState: SyncMessageState,
        waking waiter: SharedMachSemaphore?
    ) -> IncomingMessageAction {
        let work = queued == .queuedSchedulingDispatch ? .SyncStateMessages : work
        var mainRunLoopWork: IPC.IncomingMessageWork?
        if let work {
            if connection.dispatcherIsMainRunLoop {
                mainRunLoopWork = work
            } else {
                IPC.Connection.callerDispatchIncomingMessageWork(work)
            }
        }
        if queued != .notQueued {
            // Signal before the incoming messages lock is released, since syncState's reference is dropped while it is
            // still held.
            syncState.wakeUpClientRunLoop()
        }
        return IncomingMessageAction(waking: waiter, mainRunLoopWork: mainRunLoopWork)
    }

    // Queues the message with the incoming messages lock held, returning the work to dispatch, if any.
    @inline(always)
    private func enqueueIncomingMessage(
        _ connection: ReceivingConnection,
        _ message: inout ReceivedDecoder,
        _ incoming: inout IncomingMessagesState
    ) -> IPC.IncomingMessageWork? {
        if incoming.didRequestProcessTermination {
            return nil
        }
        let isThrottlingEnabled = incoming.throttlingLevel != nil
        if isThrottlingEnabled && incoming.messages.count >= IPC.maxPendingIncomingMessagesKillingThreshold {
            incoming.didRequestProcessTermination = true
            requestRemoteProcessTermination()
            return nil
        }
        incoming.messages.append(from: &message)
        if isThrottlingEnabled {
            return incoming.messages.count == 1 ? .IncomingMessages : nil
        }
        return .OneIncomingMessage
    }

    private func processIncomingSyncReply(_ message: inout ReceivedDecoder) {
        let syncRequestID = message.header().destinationID
        var reply = ReceivedDecoder()
        swap(&reply, &message)
        syncReply.withLock { syncReply in
            // Go through the stack of sync requests that have pending replies and see which one
            // this reply is for.
            for index in syncReply.pendingSyncReplies.indices.reversed()
            where syncReply.pendingSyncReplies[index].syncRequestID == syncRequestID {
                assert(syncReply.pendingSyncReplies[index].replyDecoder.isNull())
                swap(&syncReply.pendingSyncReplies[index].replyDecoder, &reply)
                let isTop = index == syncReply.pendingSyncReplies.count - 1
                incoming.withLock { incoming in
                    guard let syncState = incoming.syncState else {
                        return
                    }
                    // Keep track of the last message (that returns true for shouldDispatchMessageWhenWaitingForSyncReply())
                    // we've received before this sync reply. This is to make sure that we dispatch all messages up to this
                    // one, before the sync reply, to maintain ordering.
                    syncReply.pendingSyncReplies[index].identifierOfLastMessageToDispatchBeforeSyncReply =
                        syncState.identifierOfLastMessageToDispatchWhileWaitingForSyncReply()
                    // We got a reply to the last send message, wake up the client run loop so it can be processed.
                    if isTop {
                        syncState.wakeUpClientRunLoop()
                    }
                }
                return
            }
            // If we get here, it means we got a reply for a message that wasn't in the sync request stack or map.
            // This can happen if the send timed out, so it's fine to ignore.
        }
    }

    private func currentSyncState() -> SyncMessageState? {
        incoming.withLock { $0.syncState }
    }

    // FIXME: (rdar://126558127) @_expose(Cxx) refuses a noncopyable type, so this returns the message as a RefPtr and
    // its failure through `error`.
    /// Waits for a message on the dispatcher's thread, dispatching the sync messages that arrive meanwhile. With
    /// `anyAsyncReplyThatCanDispatchOutOfOrder`, `name` and `destinationID` are ignored, and the wait is for any async
    /// reply, or reply cancel, whose handler can dispatch out of order.
    ///
    /// A null result has `error` set.
    @used
    func waitForMessage(
        _ key: IPC.ConnectionStateKey,
        _ connection: IPC.Connection,
        _ name: IPC.MessageName,
        _ anyAsyncReplyThatCanDispatchOutOfOrder: Bool,
        _ destinationID: UInt64,
        _ deadlineUptimeNanoseconds: UInt64,
        _ interruptsIfSyncMessageArrives: Bool,
        _ dispatchesIncomingSyncMessagesWhileWaiting: Bool,
        _ error: inout IPC.Error
    ) -> IPC.DecoderRefPtr {
        var found = ReceivedDecoder()
        let waitedForName: IPC.MessageName? = anyAsyncReplyThatCanDispatchOutOfOrder ? nil : name
        let request = ActiveWait(
            messageName: waitedForName,
            destinationID: destinationID,
            interruptsIfSyncMessageArrives: interruptsIfSyncMessageArrives,
            dispatchesIncomingSyncMessagesWhileWaiting: dispatchesIncomingSyncMessagesWhileWaiting
        )
        let start = waitForMessage.withLock { wait -> WaitForMessageStart in
            startWaitForMessage(connection, request, &wait, &found)
        }
        switch start {
        case .found:
            error = .NoError
        case .failed(let startError):
            error = startError
        case .wait(let semaphore, let syncState):
            let deadline = WaitDeadline(uptimeNanoseconds: deadlineUptimeNanoseconds)
            continueWaitForMessage(connection, waitedForName, destinationID, deadline, semaphore, syncState, &found, &error)
        }
        return found.takeForCxx()
    }

    // waitForMessage's start, with its wait-for-message lock held: takes the waited-for message if it is queued, or
    // starts the wait.
    private func startWaitForMessage(
        _ connection: IPC.Connection,
        _ request: ActiveWait,
        _ wait: inout WaitForMessageState,
        _ found: inout ReceivedDecoder
    ) -> WaitForMessageStart {
        if wait.active != nil {
            return .failed(.MultipleWaitingClients)
        }
        // If the connection is already invalidated, don't even start waiting.
        // Once wait.active is set, interrupted will cover this instead.
        if !wait.shouldWaitForMessages {
            return .failed(.AttemptingToWaitOnClosedConnection)
        }
        // First, check if this message is already in the incoming messages queue.
        let search = incoming.withLock { incoming -> IncomingMessageSearch in
            var hasSyncMessage = false
            for offset in 0..<incoming.messages.count {
                let header = incoming.messages.header(at: offset)
                if isWaitedForMessage(
                    request.messageName,
                    request.destinationID,
                    header,
                    canDispatchOutOfOrder: { AsyncReplyHandlers.shared.canDispatchOutOfOrder(asyncReplyHandlersOwner, $0) }
                ) {
                    incoming.messages.remove(at: offset, into: &found)
                    return .found
                }
                if IPC.messageIsSync(header.messageName) {
                    hasSyncMessage = true
                }
            }
            return .notFound(hasSyncMessage: hasSyncMessage, syncState: incoming.syncState)
        }
        guard case .notFound(let hasIncomingSyncMessage, let syncState) = search else {
            return .found
        }
        // Don't even start waiting if we have interruptsIfSyncMessageArrives and there's a sync message already in the queue.
        if hasIncomingSyncMessage && request.interruptsIfSyncMessageArrives {
            return .failed(.SyncMessageInterruptedWait)
        }
        guard let syncState else {
            fatalError()
        }
        let semaphore: SharedMachSemaphore
        if let existing = wait.semaphore {
            semaphore = existing
        } else {
            semaphore = SharedMachSemaphore()
            wait.semaphore = semaphore
        }
        wait.active = request
        return .wait(semaphore, syncState)
    }

    // waitForMessage once its wait started: dispatches the sync messages that arrive, and waits until the message
    // fills the slot, the wait fails, or the deadline passes. The message, if found, moves to `found`.
    private func continueWaitForMessage(
        _ connection: IPC.Connection,
        _ name: IPC.MessageName?,
        _ destinationID: UInt64,
        _ deadline: WaitDeadline,
        _ semaphore: SharedMachSemaphore,
        _ syncState: SyncMessageState,
        _ found: inout ReceivedDecoder,
        _ error: inout IPC.Error
    ) {
        // Now wait for it to be set.
        while true {
            // Handle any messages that are blocked on a response from us.
            let alreadyDispatched = syncState.dispatchMessages(checking: { $0 == name && $1 == destinationID })
            // A message that filled the slot after a failure is destroyed once the lock is released.
            var abandoned = ReceivedDecoder()
            let step = waitForMessage.withLock { wait -> WaitForMessageStep in
                if alreadyDispatched {
                    wait.finish(into: &abandoned)
                    return .failed(.WaitingOnAlreadyDispatchedMessage)
                }
                if connection.inDispatchSyncMessageCount() > 0 && !deadline.isInfinite {
                    wait.finish(into: &abandoned)
                    return .failed(.AttemptingToWaitInsideSyncMessageHandling)
                }
                if wait.hasMessage {
                    wait.finish(into: &found)
                    return .found
                }
                if !connection.isValid() {
                    wait.finish(into: &abandoned)
                    return .failed(.InvalidConnection)
                }
                return .wait
            }
            switch step {
            case .found:
                error = .NoError
                return
            case .failed(let stepError):
                error = stepError
                return
            case .wait:
                break
            }

            let woken = semaphore.wait(until: deadline)
            let afterWait = waitForMessage.withLock { wait -> WaitForMessageStep in
                if !woken {
                    wait.finish(into: &abandoned)
                    return .failed(.Timeout)
                }
                if let active = wait.active, active.interrupted {
                    let shouldWaitForMessages = wait.shouldWaitForMessages
                    wait.finish(into: &abandoned)
                    return .failed(shouldWaitForMessages ? .SyncMessageInterruptedWait : .AttemptingToWaitOnClosedConnection)
                }
                return .wait
            }
            if case .failed(let waitError) = afterWait {
                error = waitError
                return
            }
        }
    }

    /// Pushes a sync request on the dispatcher's thread; false once the connection closed.
    @used
    func pushPendingSyncRequestID(_ key: IPC.ConnectionStateKey, _ syncRequestID: UInt64) -> Bool {
        syncReply.withLock { syncReply -> Bool in
            guard syncReply.shouldWaitForSyncReplies else {
                return false
            }
            syncReply.pendingSyncReplies.append(PendingSyncReply(syncRequestID: syncRequestID))
            return true
        }
    }

    /// Pops the top sync request on the dispatcher's thread, destroying any reply with the lock held.
    @used
    func popPendingSyncRequestID(_ key: IPC.ConnectionStateKey, _ syncRequestID: UInt64) {
        syncReply.withLock { syncReply in
            precondition(syncReply.pendingSyncReplies.count > 0)
            assert(syncReply.pendingSyncReplies[syncReply.pendingSyncReplies.count - 1].syncRequestID == syncRequestID)
            _ = syncReply.pendingSyncReplies.removeLast()
        }
    }

    // FIXME: (rdar://126558127) @_expose(Cxx) refuses a noncopyable type, so this returns the reply through `reply`.
    /// Waits for the reply to the top sync request on the dispatcher's thread, dispatching the messages that arrive
    /// meanwhile.
    ///
    /// `reply`, null on entry, holds the reply when the result is `.Reply`.
    ///
    /// Safety: `reply` is a stack local of `Connection::waitForSyncReply`, passed by reference, so Swift has sole
    /// access to it for the call. During the borrow Swift calls `Connection::isValid`,
    /// `SyncMessageStateDispatcher::isCurrent`, the Mach semaphore waits and `clock_gettime_nsec_np`, and
    /// `Connection::dispatchMessageFromSyncState`, which runs client handlers and the calls named at
    /// `dispatchMessageFromSyncState`, then a `Connection` deref. If a handler's invalidation leaves this call the last
    /// reference to the `SyncMessageState`, its deinit runs `SyncMessageStateDispatcher`'s `hash`, `==`, move
    /// constructor and destructor, its queued entries' destructors and `semaphore_destroy`. Only Swift's assignment of
    /// the reply, after the dispatches, reaches `reply`, through Swift's reference. A client handler, a nested
    /// `waitForSyncReply` with its own local included, cannot reach it.
    @used
    func waitForSyncReply(
        _ key: IPC.ConnectionStateKey,
        _ connection: IPC.Connection,
        _ syncRequestID: UInt64,
        _ deadlineUptimeNanoseconds: UInt64,
        _ reply: inout IPC.DecoderRefPtr
    ) -> IPC.SyncReplyWaitResult {
        let deadline = WaitDeadline(uptimeNanoseconds: deadlineUptimeNanoseconds)
        guard let syncState = currentSyncState() else {
            fatalError()
        }
        var replyDecoder = ReceivedDecoder()
        while true {
            // First, check if we have any messages that we need to process.
            syncState.dispatchMessages()
            let step = syncReply.withLock { syncReply -> SyncReplyStep in
                // Second, check if there is a sync reply at the top of the stack.
                let top = syncReply.pendingSyncReplies.count - 1
                precondition(top >= 0)
                assert(syncReply.pendingSyncReplies[top].syncRequestID == syncRequestID)
                // We found the sync reply.
                if !syncReply.pendingSyncReplies[top].replyDecoder.isNull() {
                    swap(&syncReply.pendingSyncReplies[top].replyDecoder, &replyDecoder)
                    return .reply(syncReply.pendingSyncReplies[top].identifierOfLastMessageToDispatchBeforeSyncReply)
                }
                return syncReply.shouldWaitForSyncReplies ? .wait : .closed
            }
            switch step {
            case .reply(let lastMessageToDispatch):
                if let lastMessageToDispatch {
                    // Dispatch messages (that return true for shouldDispatchMessageWhenWaitingForSyncReply()) that
                    // were received before this sync reply, in order to maintain ordering.
                    syncState.dispatchMessagesUntil(lastMessageToDispatch)
                }
                reply = replyDecoder.takeForCxx()
                return .Reply
            case .closed:
                return .ConnectionClosed
            case .wait:
                break
            }
            // Processing a sync message could cause the connection to be invalidated.
            // (If the handler ends up calling Connection::invalidate).
            // If that happens, we need to stop waiting, or we'll hang since we won't get
            // any more incoming messages.
            if !connection.isValid() {
                return .InvalidConnection
            }
            // We didn't find a sync reply yet, keep waiting.
            // This allows the WebProcess to still serve clients while waiting for the message to return.
            // Notably, it can continue to process accessibility requests, which are on the main thread.
            if !syncState.wait(until: deadline) {
                return .Timeout
            }
        }
    }

    /// Dispatches the queued sync state messages on the dispatcher's thread (a test's fully synchronous dispatch).
    @used
    func dispatchSyncStateMessagesWhileWaiting(_ key: IPC.ConnectionStateKey) {
        currentSyncState()?.dispatchMessages()
    }

    /// The dispatch scheduled for the connection's sync state messages, on the dispatcher's thread.
    @used
    func dispatchSyncStateMessages(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection) {
        guard let syncState = currentSyncState() else {
            return
        }
        syncState.dispatchScheduledMessages(for: connection, syncStateBinding)
    }

    /// Dispatches the first incoming message on the dispatcher's thread.
    @used
    func dispatchOneIncomingMessage(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection) {
        var message = ReceivedDecoder()
        let step = takeFirstIncomingMessage(&message)
        finishDispatchMessage(connection, &message, step)
    }

    /// Dispatches a throttled batch of the incoming messages on the dispatcher's thread of a valid connection,
    /// rescheduling itself first if more remain.
    @used
    func dispatchIncomingMessages(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection) {
        var message = ReceivedDecoder()
        let batch = incoming.withLock { incoming -> (count: Int, step: LockedDispatchStep) in
            guard incoming.messages.count > 0 else {
                return (0, .empty)
            }
            incoming.messages.popFirst(into: &message)
            // Incoming messages may get adding to the queue by the IPC thread while we're dispatching the messages below.
            // To make sure dispatchIncomingMessages() yields, we only ever process messages that were in the queue when
            // dispatchIncomingMessages() was called. Additionally, the message throttling may further cap the number of
            // messages to process to make sure we give the main run loop a chance to process other events.
            let pending = incoming.messages.count
            let count = incoming.numberOfMessagesToProcess(pending)
            if count < pending {
                connection.logIncomingMessagesThrottling(pending, count, message.header().messageName)
            }
            // Re-schedule ourselves *before* we dispatch the messages because we want to process follow-up messages if the client
            // spins a nested run loop while we're dispatching a message. Note that this means we can re-enter this method.
            let reschedules = !incoming.messages.isEmpty
            precondition(!reschedules || incoming.syncState != nil)
            // The reschedule is dispatched once the lock is released, before the message may go to a receive queue.
            guard !reschedules else {
                return (count, .taken)
            }
            return (count, dispatchMessageLocked(&message, &incoming))
        }
        switch batch.step {
        case .empty:
            return
        case .taken:
            // Re-dispatch after releasing the incoming messages lock, so that the connection work queue
            // doesn't wait for the lock while we wake the run loop.
            IPC.Connection.callerDispatchIncomingMessageWork(.IncomingMessages)
            dispatchMessage(connection, &message)
        default:
            finishDispatchMessage(connection, &message, batch.step)
        }
        for _ in stride(from: 1, to: batch.count, by: 1) {
            var next = ReceivedDecoder()
            let step = takeFirstIncomingMessage(&next)
            guard step != .empty else {
                return
            }
            finishDispatchMessage(connection, &next, step)
        }
    }

    /// Takes the first incoming message on the dispatcher's thread and runs dispatchMessageLocked on it, with the lock
    /// held once.
    @inline(always)
    private func takeFirstIncomingMessage(_ message: inout ReceivedDecoder) -> LockedDispatchStep {
        incoming.withLock { incoming -> LockedDispatchStep in
            guard incoming.messages.count > 0 else {
                return .empty
            }
            incoming.messages.popFirst(into: &message)
            return dispatchMessageLocked(&message, &incoming)
        }
    }

    /// Dispatches a message that the SyncMessageState queued, on the dispatcher's thread.
    ///
    /// The C++ caller keeps its reference to `decoder` for the call.
    @used
    func dispatchMessageFromSyncState(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection, _ decoder: IPC.Decoder) {
        var message = ReceivedDecoder(decoder)
        dispatchMessage(connection, &message)
    }

    // Dispatches a message on the dispatcher's thread, giving it to its receive queue if it has one.
    @inline(always)
    private func dispatchMessage(_ connection: IPC.Connection, _ message: inout ReceivedDecoder) {
        let step = incoming.withLock { dispatchMessageLocked(&message, &$0) }
        finishDispatchMessage(connection, &message, step)
    }

    // Gives the message to its receive queue, with the incoming messages lock held on the dispatcher's thread.
    @inline(always)
    private func dispatchMessageLocked(
        _ message: inout ReceivedDecoder,
        _ incoming: inout IncomingMessagesState
    ) -> LockedDispatchStep {
        guard incoming.syncState != nil else {
            return .handled
        }
        assert(incoming.syncState?.isDispatcherCurrent() == true)
        // FIXME: The matches here come from
        // toDispatch. This causes message
        // reordering, because some of the messages go to
        // the sync state's toDispatch while others
        // go to incoming.messages. Should be fixed by adding all
        // messages to one list.
        guard !incoming.receiveQueues.isEmpty else {
            return .dispatch
        }
        let header = message.header()
        let receiverName = IPC.receiverName(header.messageName)
        return enqueueToReceiveQueue(&message, receiverName, header.destinationID, &incoming) ? .handled : .dispatch
    }

    // Has the dispatcher dispatch a message no receive queue took, once the lock is released.
    @inline(always)
    private func finishDispatchMessage(
        _ connection: IPC.Connection,
        _ message: inout ReceivedDecoder,
        _ step: LockedDispatchStep
    ) {
        if step == .dispatch {
            connection.dispatchMessageNoReceiveQueueTook(&message)
        }
    }

    /// Before the connection opens.
    @used
    func enableIncomingMessagesThrottling(_ key: IPC.ConnectionStateKey) {
        incoming.withLock { incoming in
            if incoming.throttlingLevel == nil {
                incoming.throttlingLevel = 0
            }
        }
    }

    /// Any thread, once the remote process's termination is requested.
    fileprivate func didRequestProcessTermination() {
        incoming.withLock { $0.didRequestProcessTermination = true }
    }

    /// Stops the waits when the connection closes, on the connection queue.
    @used
    func connectionDidClose(_ key: IPC.ConnectionStateKey) {
        let hasPendingWaiters = syncReply.withLock { syncReply -> Bool in
            assert(syncReply.shouldWaitForSyncReplies)
            syncReply.shouldWaitForSyncReplies = false
            return !syncReply.pendingSyncReplies.isEmpty
        }
        if hasPendingWaiters {
            incoming.withLock { $0.syncState?.wakeUpClientRunLoop() }
        }
        let waiter = waitForMessage.withLock { wait -> SharedMachSemaphore? in
            assert(wait.shouldWaitForMessages)
            wait.shouldWaitForMessages = false
            guard wait.active != nil else {
                return nil
            }
            wait.active?.interrupted = true
            return wait.semaphore
        }
        waiter?.signal()
    }

    /// Registers the C++ caller's receive queue, moving the queued messages it matches to it first.
    @used
    func addReceiveQueue(
        _ key: IPC.ConnectionStateKey,
        _ connection: IPC.Connection,
        _ queue: IPC.RefCountedMessageReceiveQueue,
        _ receiverMatcher: IPC.ReceiverMatcher
    ) {
        // Enqueue any pending message to the MessageReceiveQueue that is meant to go on that queue. This is important to maintain
        // the ordering of IPC messages as some messages may get received on the IPC thread before the message receiver registered
        // itself on the main thread.
        incoming.withLock { incoming in
            func enqueueToPendingReceiveQueue(_ message: inout ReceivedDecoder) {
                let header = message.header()
                if receiverMatcher.matches(IPC.receiverName(header.messageName), header.destinationID) {
                    _ = enqueue(&message, queue, queue)
                }
            }
            if connection.isValid() {
                // FIXME: isValid() starts as true. It will be switched to start as false and toggled as true on
                // open. For the time being, check for syncState.
                if let syncState = incoming.syncState {
                    syncState.removeTakenMessages(for: connection, enqueueToPendingReceiveQueue)
                }
                incoming.messages.removeTaken(enqueueToPendingReceiveQueue)
            }
            incoming.receiveQueues.add(queue, receiverMatcher)
        }
    }

    /// Removes the receive queue that the receiver matcher names.
    @used
    func removeReceiveQueue(_ key: IPC.ConnectionStateKey, _ receiverMatcher: IPC.ReceiverMatcher) {
        incoming.withLock { $0.receiveQueues.remove(receiverMatcher) }
    }

    /// Drops the receive queues once the lock is released, on the thread that destroys the connection.
    @used
    func removeAllReceiveQueues(_ key: IPC.ConnectionStateKey) {
        var receiveQueues = ReceiveQueues()
        incoming.withLock { swap(&receiveQueues, &$0.receiveQueues) }
    }

    fileprivate func hasIncomingSyncMessage() -> Bool {
        incoming.withLock { incoming in
            (0..<incoming.messages.count).contains { IPC.messageIsSync(incoming.messages.header(at: $0).messageName) }
        }
    }

    @used
    func pendingMessageCount(_ key: IPC.ConnectionStateKey) -> Int {
        incoming.withLock { $0.messages.count }
    }

    /// Destroys the incoming messages after a termination request, on the dispatcher's thread.
    @used
    func clearIncomingMessages(_ key: IPC.ConnectionStateKey) {
        incoming.withLock { $0.messages.removeAll() }
    }

    #if canImport(Darwin)
    /// Sends the message on the calling thread if it may and nothing is queued, or queues it; any thread.
    ///
    /// A message sent directly, or refused, stays in `message` for the C++ caller to destroy. A queue growing large
    /// fills in `growingLargeReport` for the caller to report.
    ///
    /// Safety: `message` and `growingLargeReport` are stack locals of `Connection::sendMessageImpl`, which passes them
    /// by reference and gives Swift sole access for the call; it runs the report's callback after Swift returns.
    /// During the borrow, with the send lock held, Swift calls `OutgoingMachMessage`'s `send`, `isNull`, `messageName`,
    /// constructor, move constructor and destructor; the growing-large callback `Box`'s `isValid` and its copy into the
    /// report; `MonotonicTime::now`, `secondsSinceEpoch` and `Seconds::value`; and the send source's `cancel`. `send`,
    /// `isNull` and the move reach `message`, and the `Box` copy reaches `growingLargeReport`, each through Swift's
    /// reference. Nothing else has their addresses.
    @used
    func sendMessage(
        _ key: IPC.ConnectionStateKey,
        _ message: inout IPC.OutgoingMachMessage,
        _ canSendOnCallingThread: Bool,
        _ growingLargeReport: inout IPC.OutgoingMessageQueueGrowingLargeReport
    ) -> IPC.OutgoingMessageQueueResult {
        let result = send.withLock { state in
            state.sendOrQueue(&message, canSendOnCallingThread: canSendOnCallingThread, growingLargeReport: &growingLargeReport)
        }
        switch result {
        case .sent:
            return .Sent
        case .invalidConnection:
            return .InvalidConnection
        case .queued(let isFirst):
            return isFirst ? .QueuedFirst : .Queued
        }
    }

    /// Sends the queued messages until the receiver is full or gone, on the connection queue.
    @used
    func sendOutgoingMessages(_ key: IPC.ConnectionStateKey) {
        send.sendOutgoingMessages()
    }

    /// Waits until the queued messages are sent, the connection is invalid, or the deadline passes; any thread.
    @used
    func flushSentMessages(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection, _ deadlineUptimeNanoseconds: UInt64) -> IPC.Error {
        send.flushSentMessages(connection, until: WaitDeadline(uptimeNanoseconds: deadlineUptimeNanoseconds))
    }

    /// On the connection queue.
    @used
    func clearOutgoingMessages(_ key: IPC.ConnectionStateKey) {
        send.clearOutgoingMessages()
    }

    /// On the connection queue, once connected.
    @used
    func initializeSendSource(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection) {
        send.initializeSendSource(connection)
    }

    /// Invalidates the ports on the connection queue.
    @used
    func platformInvalidate(_ key: IPC.ConnectionStateKey, _ wasConnected: Bool, _ isServer: Bool, _ guardContext: UInt64) {
        send.platformInvalidate(
            wasConnected: wasConnected,
            isServer: isServer,
            guardContext: guardContext
        )
    }

    /// In open: receives on `port` on the connection queue.
    @used
    func openReceiveSource(_ key: IPC.ConnectionStateKey, _ connection: IPC.Connection, _ port: mach_port_t, _ guardContext: UInt64) {
        let storage = MachMessageReceiveStorage()
        send.openReceiveSource(connection, port: port, guardContext: guardContext) {
            var error = IPC.MachMessageReceiveResult.InvalidMessage
            let decoder = storage.receive(port, &error)
            connection.receiveSourceEventHandler(decoder.decoderIfAny, error)
        }
    }

    /// The port identifier() names; any thread.
    @used
    func identifierPort(_ key: IPC.ConnectionStateKey, _ isServer: Bool) -> mach_port_t {
        send.withLock { isServer ? $0.receivePort : $0.sendPortState.port }
    }

    /// Takes the send right `port` names, which the caller owns, before the send source exists: in platformInitialize,
    /// or on the connection queue.
    @used
    func setSendPort(_ key: IPC.ConnectionStateKey, _ port: mach_port_t) {
        send.setSendPort(port)
    }

    /// In platformInitialize.
    @used
    func setReceivePort(_ key: IPC.ConnectionStateKey, _ port: mach_port_t) {
        send.withLock { $0.receivePort = port }
    }

    /// Any thread; the old callback is destroyed once the lock is released.
    @used
    func setOutgoingMessageQueueIsGrowingLargeCallback(
        _ key: IPC.ConnectionStateKey,
        _ callback: consuming IPC.OutgoingMessageQueueIsGrowingLargeCallbackBox
    ) {
        var callback = callback
        send.withLock { swap(&$0.growingLargeCallback, &callback) }
    }
    #endif
}

extension ConnectionState: CustomReflectable {
    var customMirror: Mirror { Mirror(self, children: [:]) }
}

extension IPC.Connection: SwiftInlineStateHolder {
    typealias SwiftState = ConnectionState
}

extension IPC.Connection {
    // Connection.h keeps the members this reaches private, and its SWIFT_PRIVATE_FILEID lets only an extension in this
    // file reach them. On the connection's dispatcher thread, for a message that no receive queue took.
    @inline(always)
    fileprivate func dispatchMessageNoReceiveQueueTook(_ message: inout ReceivedDecoder) {
        let header = message.header()
        // Taken here, the decoder is freed when the dispatch returns.
        let decoder = message.take()
        if dispatchReceivedMessage(decoder, header) {
            unsafe clientDidReceiveInvalidMessage(decoder) // U5(dispatcher): only finishDispatchMessage calls this, from dispatchMessage
        }
    }

    // Dispatches the message to its receiver, returning whether the client is told that it is invalid.
    @inline(always)
    private func dispatchReceivedMessage(_ decoder: IPC.Decoder, _ header: IPC.DecoderHeader) -> Bool {
        let usesFullySynchronousMode = header.shouldUseFullySynchronousModeForTesting
        if usesFullySynchronousMode {
            if !m_fullySynchronousModeIsAllowedForTesting {
                return true
            }
            // The C++'s unsigned `++` wraps, not on purpose: a wrap needs 2^32 nested dispatches, and would make the count read as zero.
            m_inDispatchMessageMarkedToUseFullySynchronousModeForTesting &+= 1
        }

        let dispatchWhenWaitingForSyncReply = header.shouldDispatchMessageWhenWaitingForSyncReply
        let isDispatchingMessageWhileWaitingForSyncReply =
            dispatchWhenWaitingForSyncReply == .Yes
            || (dispatchWhenWaitingForSyncReply == .YesDuringUnboundedIPC
                && IPC.UnboundedSynchronousIPCScope.hasOngoingUnboundedSyncIPC())

        if isDispatchingMessageWhileWaitingForSyncReply {
            // The C++'s unsigned `++` wraps, not on purpose: a wrap needs 2^32 nested dispatches, and would make the count read as zero.
            m_inDispatchMessageMarkedDispatchWhenWaitingForSyncReplyCount &+= 1
        }

        let isInvalid = unsafe dispatchToReceiver(decoder) // U5(dispatcher): its one caller's thread

        // FIXME: For synchronous messages, we should not decrement the counter until we send a response.
        // Otherwise, we would deadlock if processing the message results in a sync message back after we exit this function.
        if isDispatchingMessageWhileWaitingForSyncReply {
            // The C++'s unsigned `--` wraps, not on purpose: it follows this call's own increment, so the count is at least one.
            m_inDispatchMessageMarkedDispatchWhenWaitingForSyncReplyCount &-= 1
        }

        if usesFullySynchronousMode {
            // The C++'s unsigned `--` wraps, not on purpose: it follows this call's own increment, so the count is at least one.
            m_inDispatchMessageMarkedToUseFullySynchronousModeForTesting &-= 1
        }

        return isInvalid && isValid()
    }

    #if canImport(Darwin)
    /// On the connection queue, for each event of the receive source: a received message, or nil and the reason.
    fileprivate func receiveSourceEventHandler(_ decoder: IPC.Decoder?, _ result: IPC.MachMessageReceiveResult) {
        // MACH_PORT_VALID: neither MACH_PORT_NULL nor MACH_PORT_DEAD.
        assert(m_receivePort != mach_port_t(MACH_PORT_NULL) && m_receivePort != mach_port_t.max)
        guard let decoder else {
            if result == .NoSenders {
                connectionDidClose()
            }
            return
        }

        let messageName = decoder.headerCopy().messageName
        if messageName == .InitializeConnection {
            assert(m_isServer)
            if m_isConnected {
                didReceiveInvalidInitializeConnection()
                return
            }
            guard unsafe takeMachSendRight(decoder) else { // U5(connection queue): this handler's queue
                didReceiveInvalidInitializeConnection()
                return
            }

            m_isConnected = true

            // If the client went away before this message was received, the send right is dead.
            // The connection stays open until it has received the messages that the client sent.
            // Then it closes on the no-senders notification.
            initializeSendSource()
            return
        }

        if shouldLogIncomingMessageHandling {
            logIncomingMessageHandling(messageName)
        }

        unsafe processIncomingMessage(decoder) // U5(connection queue): this handler's queue
    }
    #endif

    @cxx
    @implementation
    func hasIncomingSyncMessage() -> Bool {
        swiftState.hasIncomingSyncMessage()
    }

    /// Can be called from any thread.
    @cxx
    @implementation
    func dispatchDidReceiveInvalidMessage(
        _ messageName: IPC.MessageName,
        _ indicesOfObjectsFailingDecoding: IPC.IndicesOfObjectsFailingDecoding
    ) {
        swiftState.dispatchToClient(self, .DidReceiveInvalidMessage, messageName, indicesOfObjectsFailingDecoding)
    }

    /// Can be called from any thread.
    @cxx
    @implementation
    func dispatchDidCloseAndInvalidate() {
        swiftState.dispatchToClient(self, .DidClose, .Invalid, IPC.IndicesOfObjectsFailingDecoding())
    }

    @cxx
    @implementation
    func wakeUpRunLoop() {
        guard isValid() else {
            return
        }
        if m_dispatcherIsMainRunLoop {
            WTF.RunLoop.mainSingleton().wakeUp()
        }
    }

    #if WTF_PLATFORM_COCOA && !USE_EXTENSIONKIT_PROCESS_TERMINATION
    @cxx
    @implementation
    func kill(_ invalidMessageName: IPC.OptionalMessageName) -> Bool {
        if let xpcConnection = retainedXPCConnection() {
            let reasonCode: WebKitReasonCode = invalidMessageName.hasValue ? .MessageCheckKilled : .ConnectionKilled
            terminate(xpcConnection, reasonCode, invalidMessageName)
            swiftState.didRequestProcessTermination()
            return true
        }
        return false
    }

    private func terminate(
        _ xpcConnection: xpc_connection_t,
        _ reasonCode: WebKitReasonCode,
        _ invalidMessageName: IPC.OptionalMessageName
    ) {
        // Safety: terminateWithReason reads the literal reason only during the call, and the caller holds the connection.
        unsafe WebKit.terminateWithReason(xpcConnection, reasonCode, "Connection::kill", invalidMessageName)
    }
    #endif

    /// Keeps the async reply handler in `box`, or a null one, until its reply; on the sending thread, from
    /// `Connection::sendMessageWithAsyncReply` and `StreamClientConnection::sendWithAsyncReply`. The handler may be
    /// called on the thread that `makeAsyncReplyHandler`'s `callThread` names, any thread by default.
    @cxx
    @implementation
    func addAsyncReplyHandler(_ replyID: IPC.AsyncReplyID, _ box: consuming IPC.AsyncReplyHandlerBox?, _ replyCanDispatchOutOfOrder: Bool) {
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        AsyncReplyHandlers.shared.park(
            owner,
            .main,
            replyID.toUInt64(),
            box,
            canDispatchOutOfOrder: replyCanDispatchOutOfOrder
        )
    }

    /// Keeps the async reply handler in `box` until its reply, and drops a null one; on the sending thread, from
    /// `Connection::sendMessageWithAsyncReplyWithDispatcher` and `StreamClientConnection::sendWithAsyncReplyOnDispatcher`.
    /// `makeAsyncReplyHandlerWithDispatcher` makes the handler for any thread, and it dispatches the reply to its
    /// dispatcher.
    @cxx
    @implementation
    func addAsyncReplyHandlerWithDispatcher(_ replyID: IPC.AsyncReplyID, _ box: consuming IPC.AsyncReplyHandlerBox?) {
        guard box != nil else {
            return
        }
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        AsyncReplyHandlers.shared.park(
            owner,
            .withDispatcher,
            replyID.toUInt64(),
            box,
            canDispatchOutOfOrder: false
        )
    }

    /// Calls the async reply handler of `replyID` on the caller's thread, returning whether there was one: on the
    /// dispatcher from `Connection::dispatchMessage` and `waitForAnyAsyncReplyAndDispatchImmediately`, and on the main
    /// thread from `waitForAsyncReplyAndDispatchImmediately` and `RemoteLayerTreeDrawingAreaProxy`.
    @cxx
    @implementation
    func callAsyncReplyHandler(
        _ replyID: IPC.AsyncReplyID,
        _ connection: borrowing IPC.Connection?,
        _ decoder: borrowing IPC.Decoder?
    ) -> Bool {
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        return AsyncReplyHandlers.shared.callHandler(owner, .main, replyID.toUInt64(), connection, decoder)
    }

    /// Gives the async reply handler of `replyID`, if any, to the `Connection::takeAsyncReplyHandler` that calls this,
    /// on its thread: the main thread from the drawing area proxies and the IPC testing API, and the sending thread from
    /// `Connection::sendMessageWithAsyncReply` and `StreamClientConnection::sendWithAsyncReply`.
    @cxx
    @implementation
    func takeAsyncReplyHandlerForAdoption(_ replyID: IPC.AsyncReplyID) {
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        AsyncReplyHandlers.shared.takeForAdoption(owner, .main, replyID.toUInt64())
    }

    /// Gives the async reply handler with a dispatcher of `replyID`, if any, to the
    /// `Connection::takeAsyncReplyHandlerWithDispatcher` that calls this, on the sending thread: from
    /// `Connection::sendMessageWithAsyncReplyWithDispatcher` and `StreamClientConnection::sendWithAsyncReplyOnDispatcher`.
    @cxx
    @implementation
    func takeAsyncReplyHandlerWithDispatcherForAdoption(_ replyID: IPC.AsyncReplyID) {
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        AsyncReplyHandlers.shared.takeForAdoption(owner, .withDispatcher, replyID.toUInt64())
    }

    /// Whether there is an async reply handler with a dispatcher of `replyID`.
    ///
    /// Any thread; from `Connection::waitForAsyncReplyAndDispatchImmediately`'s assertion.
    @cxx
    @implementation
    func hasAsyncReplyHandlerWithDispatcher(_ replyID: IPC.AsyncReplyID) -> Bool {
        let owner = AsyncReplyHandlersOwner(asyncReplyHandlersOwnerKey())
        return AsyncReplyHandlers.shared.contains(owner, .withDispatcher, replyID.toUInt64())
    }
}

// C++ calls the free functions below, never a static member or an initializer of a Swift type: under Embedded Swift
// the generated header reaches those through the type's metadata, which Embedded Swift does not emit. Each is @used, as
// -O -wmo drops an internal declaration only C++ uses: rdar://179098545

/// `ConnectionState.create`.
@used
@_expose(Cxx)
func makeConnectionState(_ key: IPC.ConnectionStateKey) -> ConnectionState {
    ConnectionState.create(key)
}

private func readShouldLogIncomingMessageHandling() -> Bool {
    #if canImport(Darwin)
    ProcessInfo.processInfo.environment["WEBKIT_LOG_INCOMING_MESSAGES"] != nil
    #elseif canImport(Glibc)
    // Safety: only tests whether getenv returns null without dereferencing the pointer.
    unsafe getenv("WEBKIT_LOG_INCOMING_MESSAGES") != nil
    #else
    false
    #endif
}

private let shouldLogIncomingMessageHandling = readShouldLogIncomingMessageHandling()
