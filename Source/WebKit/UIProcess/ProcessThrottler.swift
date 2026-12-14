// Copyright (C) 2014-2025 Apple Inc. All rights reserved.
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
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO , PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

import Synchronization
import WebKit_Internal

extension WebKit.ProcessThrottler {
    private static let prepareToSuspendRequestID = Atomic<UInt64>(0)

    @cxx
    @implementation
    func assertionTypeForState(_ state: WebKit.ProcessThrottleState) -> WebKit.ProcessAssertionType {
        switch state {
        case .Foreground:
            return .Foreground
        case .Background:
            return m_shouldBackgroundActivitiesUseIdleJetsamBand ? .BackgroundIdleJetsam : .Background
        case .Suspended:
            return .NearSuspended
        @unknown default:
            fatalError()
        }
    }

    @cxx
    @implementation
    func updateThrottleStateNow() {
        setThrottleState(expectedThrottleState())
    }

    @cxx
    @implementation
    func setShouldBackgroundActivitiesUseIdleJetsamBand(_ shouldBackgroundActivitiesUseIdleJetsamBand: Bool) {
        if m_shouldBackgroundActivitiesUseIdleJetsamBand == shouldBackgroundActivitiesUseIdleJetsamBand {
            return
        }
        m_shouldBackgroundActivitiesUseIdleJetsamBand = shouldBackgroundActivitiesUseIdleJetsamBand

        // This looks redundant, but forces a throttle state => process assertion type recomputation.
        if m_state == .Background {
            setThrottleState(.Background)
        }
    }

    @cxx
    @implementation
    func setThrottleState(_ newState: WebKit.ProcessThrottleState) {
        #if !USE_RUNNINGBOARD
        assertionFailure()
        #endif

        WebKit.ProcessThrottler.assertIfCalledFromBackgroundThread()

        let didChange = m_state != newState
        m_state = newState

        // It's possible for the throttle state to be unchanged but the assertion type to change due to
        // m_shouldBackgroundActivitiesUseIdleJetsamBand, so this has to be called unconditionally.
        acquireAssertion(assertionTypeForState(newState))

        if didChange && m_isConnectedToProcess {
            m_process.get().didChangeThrottleState(newState)
        }
    }

    private static var removeAllAssertionsTimeout: WTF.Seconds { WTF.Seconds(WebKit.removeAllAssertionsTimeoutInSeconds) }

    @cxx
    @implementation
    func setShouldDropNearSuspendedAssertionAfterDelay(_ shouldDropAfterDelay: Bool) {
        if m_shouldDropNearSuspendedAssertionAfterDelay == shouldDropAfterDelay {
            return
        }

        m_shouldDropNearSuspendedAssertionAfterDelay = shouldDropAfterDelay
        if shouldDropAfterDelay {
            if isHoldingNearSuspendedAssertion() {
                m_dropNearSuspendedAssertionTimer.startOneShot(Self.removeAllAssertionsTimeout)
            }
        } else {
            m_dropNearSuspendedAssertionTimer.stop()
        }
    }

    @cxx
    @implementation
    func clearPendingRequestToSuspend() {
        m_prepareToSuspendTimeoutTimer.stop()
        m_pendingRequestToSuspendID = .init()
    }

    @cxx
    @implementation
    static func isValidBackgroundActivity(_ activity: WebKit.ProcessThrottlerActivity?) -> Bool {
        guard let activity else {
            return false
        }
        return activity.isValid() && !activity.isForeground()
    }

    @cxx
    @implementation
    static func isValidForegroundActivity(_ activity: WebKit.ProcessThrottlerActivity?) -> Bool {
        guard let activity else {
            return false
        }
        return activity.isValid() && activity.isForeground()
    }

    // PROCESSTHROTTLER_RELEASE_LOG: ProcessSuspension's release log, "%p - [PID=%d] ProcessThrottler::" and the message.
    private func logProcessSuspension(_ message: Swift.String) {
        let pid = m_process.get().processID()
        WebKit.LogChannel.ProcessSuspension().releaseLog
            .log("\(self.logIdentifier().description, privacy: .public) - [PID=\(pid)] ProcessThrottler::\(message, privacy: .public)")
    }

    @cxx
    @implementation
    func invalidateAllActivitiesAndDropAssertion() {
        logProcessSuspension("invalidateAllActivitiesAndDropAssertion:")
        invalidateAllActivities()
        clearPendingRequestToSuspend()
        m_dropNearSuspendedAssertionTimer.stop()
        clearAssertion()
    }

    @cxx
    @implementation
    func didConnectToProcess(_ process: WebKit.AuxiliaryProcessProxy) {
        logProcessSuspension("didConnectToProcess")
        precondition(m_assertion.get() == nil)

        m_isConnectedToProcess = true
        updateThrottleStateNow()
        precondition(
            m_assertion.get() != nil || (m_state == .Suspended && !m_shouldTakeNearSuspendedAssertion)
        )
    }

    @cxx
    @implementation
    func didDisconnectFromProcess() {
        logProcessSuspension("didDisconnectFromProcess:")

        m_dropNearSuspendedAssertionTimer.stop()
        clearPendingRequestToSuspend()
        m_isConnectedToProcess = false
        m_assertion = .init()
    }

    @cxx
    @implementation
    func prepareToSuspendTimeoutTimerFired() {
        logProcessSuspension("prepareToSuspendTimeoutTimerFired: Updating process assertion to allow suspension")
        precondition(m_pendingRequestToSuspendID.has_value())
        updateThrottleStateNow()
    }

    @cxx
    @implementation
    func dropNearSuspendedAssertionTimerFired() {
        logProcessSuspension("dropNearSuspendedAssertionTimerFired: Removing near-suspended process assertion")
        precondition(isHoldingNearSuspendedAssertion())
        assert(m_shouldDropNearSuspendedAssertionAfterDelay)
        clearAssertion()
    }

    @cxx
    @implementation
    func processReadyToSuspend() {
        logProcessSuspension("processReadyToSuspend: Updating process assertion to allow suspension")

        precondition(m_pendingRequestToSuspendID.has_value())
        clearPendingRequestToSuspend()

        if m_state != .Suspended {
            updateThrottleStateNow()
        }
    }

    @cxx
    @implementation
    func sendPrepareToSuspendIPC(_ isSuspensionImminent: WebKit.IsSuspensionImminent) {
        if !m_isConnectedToProcess {
            return
        }

        if let pendingRequestID = Swift.Optional(fromCxx: m_pendingRequestToSuspendID) {
            // Do not send a new PrepareToSuspend IPC for imminent suspension if we've already sent a non-imminent PrepareToSuspend IPC.
            precondition(isSuspensionImminent == .Yes)
            logProcessSuspension(
                "sendPrepareToSuspendIPC: Not sending PrepareToSuspend(isSuspensionImminent=1) IPC because there is already one in flight (\(pendingRequestID))"
            )
        } else {
            // Wraps as the C++ counter does; a repeated ID would match a stale PrepareToSuspend reply.
            let requestID = Self.prepareToSuspendRequestID.wrappingAdd(1, ordering: .relaxed).newValue
            #if os(Linux)
            m_pendingRequestToSuspendID = .init(CUnsignedLong(requestID))
            #else
            m_pendingRequestToSuspendID = .init(requestID)
            #endif
            let process = m_process.get()
            let remainingRunTime = WebKit.ProcessAssertion.remainingRunTimeInSeconds(process.processID())
            let imminent = isSuspensionImminent == .Yes ? 1 : 0
            #if canImport(os)
            WebKit.LogChannel.ProcessSuspension().releaseLog
                .log(
                    "\(self.logIdentifier().description, privacy: .public) - [PID=\(process.processID())] ProcessThrottler::sendPrepareToSuspendIPC: Sending PrepareToSuspend(\(requestID), isSuspensionImminent=\(imminent)) IPC, remainingRunTime=\(remainingRunTime, format: .fixed(precision: 6))s"
                )
            #else
            WebKit.LogChannel.ProcessSuspension().releaseLog
                .log(
                    "\(self.logIdentifier().description, privacy: .public) - [PID=\(process.processID())] ProcessThrottler::sendPrepareToSuspendIPC: Sending PrepareToSuspend(\(requestID), isSuspensionImminent=\(imminent)) IPC, remainingRunTime=\(remainingRunTime)s"
                )
            #endif
            let weakThis = WebKit.WeakPtrProcessThrottler(self, .Yes)
            process.sendPrepareToSuspend(
                isSuspensionImminent,
                remainingRunTime,
                consuming: .init {
                    if let throttler = weakThis.get(),
                        let pendingID = Swift.Optional(fromCxx: throttler.m_pendingRequestToSuspendID),
                        UInt64(pendingID) == requestID
                    {
                        throttler.processReadyToSuspend()
                    }
                }
            )
        }

        setThrottleState(isSuspensionImminent == .Yes ? .Suspended : .Background)
    }

    @cxx
    @implementation
    func clearAssertion() {
        if m_assertion.get() == nil {
            return
        }

        logProcessSuspension("clearAssertion:")

        if !m_prepareToDropLastAssertionTimeoutTimer.isActive() {
            m_prepareToDropLastAssertionTimeoutTimer.startOneShot(WTF.Seconds(10))
        }

        let assertion = m_assertion
        m_assertion = .init()
        m_assertionToClearAfterPrepareToDropLastAssertion = assertion
        let weakThis = WebKit.WeakPtrProcessThrottler(self, .Yes)
        let process = m_process.get()
        process.prepareToDropLastAssertion(
            consuming: .init {
                weakThis.get()?.dropLastAssertion()
            }
        )
    }

    @cxx
    @implementation
    func uiAssertionWillExpireImminently() {
        logProcessSuspension("uiAssertionWillExpireImminently:")
        sendPrepareToSuspendIPC(.Yes)
        invalidateAllActivities()
        m_prepareToSuspendTimeoutTimer.stop()
    }

    @cxx
    @implementation
    func assertionWasInvalidated() {
        logProcessSuspension("assertionWasInvalidated:")
        invalidateAllActivities()
    }

    @cxx
    @implementation
    func setShouldTakeNearSuspendedAssertion(_ shouldTakeNearSuspendedAssertion: Bool) {
        m_shouldTakeNearSuspendedAssertion = shouldTakeNearSuspendedAssertion
        if shouldTakeNearSuspendedAssertion {
            if m_assertion.get() == nil && m_isConnectedToProcess {
                logProcessSuspension("setShouldTakeNearSuspendedAssertion: Taking near-suspended assertion")
                setThrottleState(.Suspended)
            }
        } else if isHoldingNearSuspendedAssertion() {
            logProcessSuspension("setShouldTakeNearSuspendedAssertion: Releasing near-suspended assertion")
            m_dropNearSuspendedAssertionTimer.stop()
            clearAssertion()
        }
    }

    @cxx
    @implementation
    func prepareToDropLastAssertionTimeoutTimerFired() {
        logProcessSuspension("prepareToDropLastAssertionTimeoutTimerFired:")
        m_assertionToClearAfterPrepareToDropLastAssertion = .init()
    }

    @cxx
    @implementation
    func dropLastAssertion() {
        logProcessSuspension("clearAssertion: Releasing near-suspended assertion")
        m_prepareToDropLastAssertionTimeoutTimer.stop()
        m_assertionToClearAfterPrepareToDropLastAssertion = .init()
        if m_assertion.get() == nil {
            m_process.get().didDropLastAssertion()
        }
    }
}

extension WebKit.ProcessThrottlerTimedActivity {
    @cxx
    @implementation
    func updateTimer() {
        if m_activity.get() == nil {
            m_timer.stop()
        } else {
            m_timer.startOneShot(m_timeout)
        }
    }

    @cxx
    @implementation
    func setTimeout(_ timeout: WTF.Seconds) {
        if timeout.value() < 0 || m_timeout.value() == timeout.value() {
            return
        }

        m_timeout = timeout

        if m_timer.isActive() {
            let secondsUntilFire = max(m_timer.secondsUntilFire().value(), 0)
            m_timer.startOneShot(WTF.Seconds(timeout.value() > secondsUntilFire ? timeout.value() - secondsUntilFire : 0))
        }
    }
}
