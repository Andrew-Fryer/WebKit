// Copyright (C) 2010-2020 Apple Inc. All rights reserved.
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

import Dispatch
import Foundation
import Synchronization
import WebKit_Platform_IPC

// DISPATCH_MACH_SEND_POSSIBLE: XPCSPI.h declares it only with the public SDK, and the internal SDK's private dispatch
// header that declares it otherwise isn't in a module this file imports.
private let machSendPossibleEvent: UInt = 0x8

/// The send port and what the connection knows of its receiver.
///
/// The connection owns the port's send right; a source's cancel handler releases it.
enum SendPortState {
    /// No send source: MACH_PORT_NULL, MACH_PORT_DEAD, or a send right that initializeSendSource has not connected.
    case unconnected(mach_port_t)
    /// Connected to a live send port, with its send-possible source.
    case connected(mach_port_t, any DispatchSourceMachSend)
    /// The receiver is gone. Messages are dropped instead of queued, and flushSentMessages() can't succeed anymore. No
    /// source; the port is MACH_PORT_DEAD at initializeSendSource, or MACH_PORT_NULL after a failed send or
    /// platformInvalidate.
    case receiverGone(mach_port_t)

    /// The port in every state; setting it keeps the state and its source.
    var port: mach_port_t {
        get {
            switch self {
            case .unconnected(let port), .receiverGone(let port):
                return port
            case .connected(let port, _):
                return port
            }
        }
        set {
            switch self {
            case .unconnected:
                self = .unconnected(newValue)
            case .connected(_, let source):
                self = .connected(newValue, source)
            case .receiverGone:
                self = .receiverGone(newValue)
            }
        }
    }

    // wasConnected is only used on the connection queue and when opening. Whether the send source exists is what says
    // whether the connection can send, with the send lock held, on any thread.
    @inline(always)
    var connectedPort: mach_port_t? {
        guard case .connected(let port, _) = self else {
            return nil
        }
        return port
    }

    var isReceiverGone: Bool {
        guard case .receiverGone = self else {
            return false
        }
        return true
    }
}

/// The flushes waiting for the outgoing messages to be sent, as waits on one semaphore.
struct FlushWaiters {
    /// The waits that the next send of every queued message signals.
    private(set) var waiting = 0
    /// The flushes that registered and have not returned.
    private(set) var registered = 0
    /// Made on the first flush that has to wait, and never replaced.
    private(set) var semaphore: SharedMachSemaphore?

    /// Adds a wait, and on a flush's first one registers the flush; returns the semaphore it waits on.
    mutating func addWaiter(firstTime: Bool) -> SharedMachSemaphore {
        if firstTime {
            registered += 1
        }
        waiting += 1
        if let semaphore {
            return semaphore
        }
        let semaphore = SharedMachSemaphore()
        self.semaphore = semaphore
        return semaphore
    }

    @inline(always)
    mutating func signalAll() {
        let count = waiting
        guard count > 0, let semaphore else {
            return
        }
        waiting = 0
        for _ in 0..<count {
            semaphore.signal()
        }
    }

    /// Every return of a flush that registered goes through this; the last one drains the signals nobody waits for.
    mutating func settle() {
        registered -= 1
        guard registered == 0 else {
            return
        }
        waiting = 0
        guard let semaphore else {
            return
        }
        while semaphore.tryWait() {
        }
    }
}

/// The outgoing messages and the port they are sent to, which the send lock guards, on Cocoa.
///
/// The send lock guards the outgoing messages and the state that the platform sends them with. On
/// Cocoa, a thread only sends a message itself if no message is queued, and holds the send lock for
/// the duration of the mach_msg() call. The connection queue drops it while it sends a queued
/// message, but only takes the message off the queue once it has been sent, so that no thread
/// sends ahead of it. On other platforms, it is dropped for the duration of the syscall that
/// sends a message, because that code can close the connection, which takes the send lock. No other
/// lock of the connection is taken, and no client code runs, while it is held.
struct ConnectionSendState: ~Copyable {
    var outgoing = MessageRing<IPC.OutgoingMachMessage>()
    var inFlightName = IPC.MessageName.Invalid
    // Only this file sets it, so only this file's code decides which send right the connection owns and releases.
    fileprivate(set) var sendPortState = SendPortState.unconnected(mach_port_t(MACH_PORT_NULL))
    // The server's receive port, for identifier(); the connection queue owns the right.
    var receivePort = mach_port_t(MACH_PORT_NULL)
    // Non-nil from open until the connection queue cancels it.
    var receiveSource: (any DispatchSourceMachReceive)?
    var flush = FlushWaiters()
    var growingLargeCallback = IPC.OutgoingMessageQueueIsGrowingLargeCallbackBox()
    var lastGrowingLargeCallTime = WTF.MonotonicTime()

    init() {
    }

    var hasUnsentMessages: Bool { !outgoing.isEmpty || sendPortState.isReceiverGone }

    /// Cancels any send source; the port becomes MACH_PORT_NULL, and a gone receiver stays gone.
    mutating func cancelSendSource() {
        switch sendPortState {
        case .unconnected:
            sendPortState = .unconnected(mach_port_t(MACH_PORT_NULL))
        case .connected(_, let source):
            source.cancel()
            sendPortState = .unconnected(mach_port_t(MACH_PORT_NULL))
        case .receiverGone:
            sendPortState = .receiverGone(mach_port_t(MACH_PORT_NULL))
        }
    }

    mutating func markReceiverGone() {
        // No message can be sent anymore, so drop them all. This releases the send rights that they carry.
        // For example, a queued InitializeConnection message carries the send right to this connection's
        // receive port, and this connection only gets the no-senders notification that closes it once that
        // send right is released.
        sendPortState = .receiverGone(sendPortState.port)
        outgoing = MessageRing()
    }

    /// After a send fails: the receiver has destroyed the receive right of the send port.
    mutating func cancelSendSourceAndMarkReceiverGone() {
        cancelSendSource()
        markReceiverGone()
    }

    /// A message sent directly, or refused, stays in `message`.
    mutating func sendOrQueue(
        _ message: inout IPC.OutgoingMachMessage,
        canSendOnCallingThread: Bool,
        growingLargeReport report: inout IPC.OutgoingMessageQueueGrowingLargeReport
    ) -> SendOrQueue {
        if canSendOnCallingThread && outgoing.isEmpty, let port = sendPortState.connectedPort {
            switch message.send(port) {
            case .Success:
                break
            case .Timeout:
                outgoing.append(from: &message)
            default:
                cancelSendSourceAndMarkReceiverGone()
            }
            return .sent
        }
        if sendPortState.isReceiverGone {
            return .invalidConnection
        }
        let isFirst = outgoing.isEmpty
        outgoing.append(from: &message)
        let count = outgoing.count
        guard shouldNotifyOfQueueGrowingLarge(count) else {
            return .queued(isFirst: isFirst)
        }
        report.callback = growingLargeCallback
        report.outgoingMessagesCount = count
        let mostCommon = mostCommonOutgoingMessageName()
        report.mostCommonName = mostCommon.name
        report.mostCommonCount = mostCommon.count
        lastGrowingLargeCallTime = WTF.MonotonicTime.now()
        return .queued(isFirst: isFirst)
    }

    private func shouldNotifyOfQueueGrowingLarge(_ count: Int) -> Bool {
        guard growingLargeCallback.isValid(), count > Int(IPC.largeOutgoingMessageQueueCountThreshold) else {
            return false
        }
        let elapsed = WTF.MonotonicTime.now().secondsSinceEpoch().value() - lastGrowingLargeCallTime.secondsSinceEpoch().value()
        return elapsed >= IPC.largeOutgoingMessageQueueTimeThreshold.value()
    }

    // The first name to reach the highest count, in queue order; the slot being sent counts as its message.
    private func mostCommonOutgoingMessageName() -> MostCommonMessageName {
        var counts: [IPC.MessageName: UInt32] = [:]
        var most = MostCommonMessageName(name: .Invalid, count: 0)
        for offset in 0..<outgoing.count {
            let name = outgoing.messageName(at: offset) ?? inFlightName
            let count = counts[name, default: 0] + 1
            counts[name] = count
            if count > most.count {
                most = MostCommonMessageName(name: name, count: count)
            }
        }
        return most
    }

    /// The port to send the first message to, or nil when the loop ends.
    mutating func takeFirstForSend(into sendingMessage: inout IPC.OutgoingMachMessage) -> mach_port_t? {
        guard let port = sendPortState.connectedPort, !outgoing.isEmpty else {
            if !hasUnsentMessages {
                flush.signalAll()
            }
            return nil
        }
        outgoing.takeFirst(into: &sendingMessage)
        inFlightName = sendingMessage.messageName()
        return port
    }

    mutating func finishSend(_ result: IPC.MachMessageSendResult, of sendingMessage: inout IPC.OutgoingMachMessage) -> mach_port_t? {
        // A message that the receiver had no room for stays first, and markReceiverGone() drops the
        // message if the receiver is gone.
        switch result {
        case .Success:
            sendingMessage = IPC.OutgoingMachMessage()
            outgoing.removeTakenFirst()
        case .Timeout:
            outgoing.returnFirst(from: &sendingMessage)
            return nil
        default:
            // The other end has destroyed the receive right to the port we are trying to send to.
            // Cancel the send source, so that we do not try to send more messages needlessly. This
            // instance is invalidated once it gets the NO_SENDERS notification. See markReceiverGone().
            cancelSendSourceAndMarkReceiverGone()
            sendingMessage = IPC.OutgoingMachMessage()
        }
        return takeFirstForSend(into: &sendingMessage)
    }

    /// Returns the receive right for the caller to destroy when no source owns it.
    mutating func platformInvalidate(wasConnected: Bool, isServer: Bool) -> mach_port_t {
        let connectionReceivePort = receivePort
        if wasConnected {
            cancelSendSource()
        } else if case .unconnected(let port) = sendPortState, port != mach_port_t(MACH_PORT_NULL) && port != mach_port_t(MACH_PORT_DEAD) {
            // Without a source, the state owns the right; once connected, the source's cancel handler releases it.
            assert(!isServer)
            releaseSendRight(port)
            sendPortState.port = mach_port_t(MACH_PORT_NULL)
        }
        receivePort = mach_port_t(MACH_PORT_NULL)
        guard let source = receiveSource else {
            assert(!wasConnected)
            assert(connectionReceivePort == mach_port_t(MACH_PORT_NULL) || isServer)
            return connectionReceivePort
        }
        // For a short period of time, when isServer is true and open() has been called, receiveSource has been initialized
        // but wasConnected has not been set to true yet. In this case, we need to cancel receiveSource instead of destroying
        // receivePort ourselves.
        source.cancel()
        receiveSource = nil
        return mach_port_t(MACH_PORT_NULL)
    }
}

@available(*, unavailable)
extension ConnectionSendState: Sendable {
}

/// The connection queue's receive right, once no source or message can use it.
private func destroyReceiveRight(_ port: mach_port_t, _ guardContext: UInt64) {
    #if !WTF_PLATFORM_WATCHOS
    _ = mach_port_unguard(machTaskSelf, port, mach_port_context_t(guardContext))
    #endif
    IPC.clearNoSenderNotifications(port)
    _ = mach_port_mod_refs(machTaskSelf, port, MACH_PORT_RIGHT_RECEIVE, -1)
}

/// Releases the connection's send right; only platformInvalidate and the send source's cancel handler call it.
private func releaseSendRight(_ port: mach_port_t) {
    // Safety: each caller releases the right the state owns, once: platformInvalidate the port it clears while no
    // source exists, and the cancel handler the port it took from the state when initializeSendSource made the source.
    unsafe WTF.deallocateSendRightSafely(port)
}

extension IPC.Connection {
    @cxx
    @implementation
    func remoteProcessID() -> pid_t {
        guard let connection = retainedXPCConnection() else {
            return 0
        }
        return xpc_connection_get_pid(connection)
    }
}

/// The connection's send operations, each taking the lock as it needs it.
extension ConnectionSendLock {
    /// Takes the send right `port` names, which the caller owns, before the send source exists.
    func setSendPort(_ port: mach_port_t) {
        withLock { state in
            assert(state.sendPortState.port == mach_port_t(MACH_PORT_NULL))
            state.sendPortState.port = port
        }
    }

    /// On the connection queue.
    func sendOutgoingMessages() {
        // While the send lock is dropped, other threads can append to outgoing, which can move
        // its storage, so hold onto the message itself. The message stays first in the queue, a thread
        // only sends directly when no message is queued, and only the connection queue sends queued
        // messages, so neither the message nor sendPortState changes meanwhile.
        var sendingMessage = IPC.OutgoingMachMessage()
        var sendPort = withLock { state in state.takeFirstForSend(into: &sendingMessage) }
        while let port = sendPort {
            // Drops the send lock while it sends, so that other threads can queue messages in the meantime.
            // FIXME (rdar://188839922): Send with the send lock held, as a direct send does.
            let result = sendingMessage.send(port)
            sendPort = withLock { state in state.finishSend(result, of: &sendingMessage) }
        }
    }

    /// On the connection queue.
    func clearOutgoingMessages() {
        // Destroyed after the send lock is released, since destroying a message makes syscalls.
        var dropped = MessageRing<IPC.OutgoingMachMessage>()
        withLock { state in
            swap(&state.outgoing, &dropped)
            state.flush.signalAll()
        }
    }

    /// On the connection queue, once connected.
    func initializeSendSource(_ connection: IPC.Connection) {
        let queue = connection.retainedConnectionDispatchQueue()
        withLock { state in
            let sendPort = state.sendPortState.port
            if sendPort == mach_port_t(MACH_PORT_DEAD) {
                state.markReceiverGone()
                return
            }
            precondition(sendPort != mach_port_t(MACH_PORT_NULL))
            // One source per right: a second would release the right a second time when it is cancelled.
            precondition(state.sendPortState.connectedPort == nil)
            let source = DispatchSource.makeMachSendSource(
                port: sendPort,
                eventMask: DispatchSource.MachSendEvent(rawValue: machSendPossibleEvent),
                queue: queue
            )
            state.sendPortState = .connected(sendPort, source)
            // Messages queued before the source was registered get no send-possible notification, so send
            // them once the source is registered.
            source.setRegistrationHandler { [self] in
                withExtendedLifetime(connection) { sendOutgoingMessages() }
            }
            // The receiver may have room for the queued messages now.
            source.setEventHandler { [self] in
                withExtendedLifetime(connection) { sendOutgoingMessages() }
            }
            source.setCancelHandler {
                // Release our send right.
                releaseSendRight(sendPort)
            }
            source.resume()
        }
    }

    /// On the connection queue; a receive right that no source owns is destroyed once the lock is released.
    func platformInvalidate(wasConnected: Bool, isServer: Bool, guardContext: UInt64) {
        let port = withLock { state in
            state.platformInvalidate(wasConnected: wasConnected, isServer: isServer)
        }
        if port != mach_port_t(MACH_PORT_NULL) {
            destroyReceiveRight(port, guardContext)
        }
    }

    /// In open, once the receive right has its no-senders notification; the source owns the right from here.
    func openReceiveSource(
        _ connection: IPC.Connection,
        port: mach_port_t,
        guardContext: UInt64,
        eventHandler: @escaping DispatchSourceProtocol.DispatchSourceHandler
    ) {
        guard let queue = connection.retainedConnectionDispatchQueue() else {
            fatalError()
        }
        let source = DispatchSource.makeMachReceiveSource(port: port, queue: queue)
        source.setEventHandler(handler: eventHandler)
        source.setCancelHandler {
            withExtendedLifetime(connection) { destroyReceiveRight(port, guardContext) }
        }
        withLock { state in
            assert(state.receiveSource == nil)
            state.receiveSource = source
        }
        queue.async { source.resume() }
    }

    /// Any thread.
    ///
    /// isValid() is read before each time the lock is taken; it is not part of this state.
    func flushSentMessages(_ connection: IPC.Connection, until deadline: WaitDeadline) -> IPC.Error {
        var registered = false
        repeat {
            let valid = connection.isValid()
            let wasRegistered = registered
            let step = withLock { state -> FlushStep in
                if !valid || !state.hasUnsentMessages {
                    if wasRegistered {
                        state.flush.settle()
                    }
                    return .done(valid ? .NoError : .InvalidConnection)
                }
                return .wait(state.flush.addWaiter(firstTime: !wasRegistered))
            }
            switch step {
            case .done(let result):
                return result
            case .wait(let semaphore):
                registered = true
                _ = semaphore.wait(until: deadline)
            }
        } while deadline.isInfinite || deadline.remainingNanoseconds > 0
        withLock { state in state.flush.settle() }
        return .Timeout
    }
}

struct MostCommonMessageName: Sendable {
    let name: IPC.MessageName
    let count: UInt32
}

enum SendOrQueue: Sendable {
    case sent
    case invalidConnection
    case queued(isFirst: Bool)
}

enum FlushStep: Sendable {
    case done(IPC.Error)
    case wait(SharedMachSemaphore)
}
