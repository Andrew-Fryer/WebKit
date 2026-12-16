// Copyright (C) 2024 Apple Inc. All rights reserved.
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

public import WebCore_Private.Core.LocalFrame
internal import WebCore_Private.Core.Page
internal import WebCore_Private.Core.ResourceMonitor
internal import WebCore_Private.Core.ResourceMonitorChecker
#if canImport(os)
internal import os
#endif
#if os(Linux)
internal import WebCore_Private.Core.ResourceMonitorDispatch
#endif

#if canImport(os)
/// The ResourceMonitoring log channel, which the resource monitors and their checker share.
let resourceMonitoringLogger = Logger(subsystem: "com.apple.WebKit", category: "ResourceMonitoring")
#else
/// The ResourceMonitoring log channel, which the resource monitors and their checker share.
///
/// Without the os module (off the Apple platforms) its messages are dropped, as ScrollAnchoringController's are.
let resourceMonitoringLogger = ResourceMonitoringLogger()

/// What the resource monitors call of os's Logger: messages are not formatted, and their values not evaluated.
struct ResourceMonitoringLogger {
    /// Drops a message.
    func log(_ message: ResourceMonitoringLogMessage) {}
    /// Drops an error message.
    func error(_ message: ResourceMonitoringLogMessage) {}
}

/// A log message written as os's OSLogMessage is, with the interpolations the resource monitors use.
struct ResourceMonitoringLogMessage: ExpressibleByStringInterpolation {
    /// os's OSLogPrivacy cases the messages use.
    enum Privacy {
        case `public`
        case sensitive
    }

    /// os's OSLogFloatFormatting cases the messages use.
    enum Format {
        case fixed(precision: Int)
    }

    /// The interpolations, whose values are not evaluated.
    struct StringInterpolation: StringInterpolationProtocol {
        init(literalCapacity: Int, interpolationCount: Int) {}
        mutating func appendLiteral(_ literal: Swift.String) {}
        mutating func appendInterpolation<T>(_ value: @autoclosure () -> T, format: Format? = nil, privacy: Privacy? = nil) {}
    }

    init(stringLiteral value: Swift.String) {}
    init(stringInterpolation: StringInterpolation) {}
}
#endif

#if os(Linux)
extension WTF {
    /// MainThreadBlocks.h's callOnMainThreadWithBlock, which WTF declares on the Apple platforms only.
    // FIXME: Remove @_optimize(none) on Linux once ThinLTO block-descriptor promotion no longer fails.
    @_optimize(none)
    static func callOnMainThreadWithBlock(_ block: @escaping @Sendable () -> Void) {
        WebCore.callOnMainThreadWithBlock(block)
    }

    /// MainThreadBlocks.h's callOnMainRunLoopWithBlock, which WTF declares on the Apple platforms only.
    // FIXME: Remove @_optimize(none) on Linux once ThinLTO block-descriptor promotion no longer fails.
    @_optimize(none)
    static func callOnMainRunLoopWithBlock(_ block: @escaping @Sendable () -> Void) {
        WebCore.callOnMainRunLoopWithBlock(block)
    }
}
#endif

extension WebCore.ResourceMonitor {
    /// Sets whether the frame is eligible for offloading.
    ///
    /// An eligible frame stays so, and its network usage is checked unless its parent frame's monitor is eligible too.
    @cxx
    @implementation
    public func setEligibility(_ eligibility: WebCore.ResourceMonitorEligibility) {
        if m_eligibility == eligibility || m_eligibility == .Eligible {
            return
        }

        m_eligibility = eligibility
        if !isEligible() {
            return
        }

        if let frame = m_frame.get() {
            resourceMonitoringLogger.log(
                "ResourceMonitor(frame \(frame.frameID().toUInt64()))::Frame (\(resourceMonitorLogString(self.frameURLString()), privacy: .sensitive)) was set as eligible."
            )
        }

        if let parentMonitor = parentResourceMonitorIfExists(), parentMonitor.isEligible() {
            return
        }
        checkNetworkUsageExcessIfNecessary()
    }

    /// Adds the bytes a load used to the frame's network usage, and to its parent frame's when it has a monitor.
    @cxx
    @implementation
    public func addNetworkUsage(_ bytes: Int) {
        if m_networkUsageExceed {
            return
        }

        if !m_networkUsage.hasOverflowed() {
            let networkUsage: UInt = m_networkUsage.value()
            let (sum, overflow) = networkUsage.addingReportingOverflow(UInt(bitPattern: bytes))
            if overflow {
                m_networkUsage.overflowed()
            } else {
                m_networkUsage = WTF.CheckedSize(sum)
            }
        }

        if let parentMonitor = parentResourceMonitorIfExists() {
            parentMonitor.addNetworkUsage(bytes)
        } else if isEligible() {
            checkNetworkUsageExcessIfNecessary()
        }
    }

    /// Logs the eligibility the checker gave a load of the frame, and sets it.
    @cxx
    @implementation
    func continueAfterDidReceiveEligibility(
        _ eligibility: WebCore.ResourceMonitorEligibility,
        _ resourceURLString: WTF.String,
        _ resourceType: WebCore.ContentExtensions.ResourceTypes
    ) {
        guard let frame = m_frame.get(), frame.page() != nil else {
            return
        }

        // The strings are made only when the line is logged, as RELEASE_LOG makes its arguments.
        let resourceTypeName = ContentRuleListLoadInfo.resourceTypeName(resourceType.toRaw())
        let eligibilityName = eligibility == .Eligible ? "eligible" : "not eligible"
        resourceMonitoringLogger.log(
            "ResourceMonitor(frame \(frame.frameID().toUInt64()))::resourceURL \(resourceMonitorLogString(resourceURLString), privacy: .sensitive) mainDocumentURL \(resourceMonitorLogString(self.mainFrameURLString()), privacy: .sensitive) frameURL \(resourceMonitorLogString(self.frameURLString()), privacy: .sensitive) (\(resourceTypeName.description, privacy: .public)) is set as \(eligibilityName, privacy: .public)."
        )
        setEligibility(eligibility)
    }

    /// Gives the frame a new network usage threshold, and its parent frame's monitor too when it has one.
    @cxx
    @implementation
    public func updateNetworkUsageThreshold(_ threshold: Int) {
        if m_networkUsageThreshold == threshold {
            return
        }

        if let frame = m_frame.get() {
            resourceMonitoringLogger.log(
                "ResourceMonitor(frame \(frame.frameID().toUInt64()))::Update network usage threshold: threshold=\(UInt(bitPattern: threshold))"
            )
        }
        m_networkUsageThreshold = threshold

        if let parentMonitor = parentResourceMonitorIfExists() {
            parentMonitor.updateNetworkUsageThreshold(threshold)
        } else if isEligible() {
            checkNetworkUsageExcessIfNecessary()
        }
    }

    /// Tells the frame's client once the frame has used more than its network usage threshold.
    @cxx
    @implementation
    func checkNetworkUsageExcessIfNecessary() {
        assert(!(parentResourceMonitorIfExists()?.isEligible() ?? false))
        assert(isEligible())
        if m_networkUsageExceed {
            return
        }

        let networkUsage: UInt = m_networkUsage.hasOverflowed() ? .max : m_networkUsage.value()
        guard m_networkUsage.hasOverflowed() || networkUsage > UInt(bitPattern: m_networkUsageThreshold) else {
            return
        }

        m_networkUsageExceed = true
        guard let frame = m_frame.get() else {
            return
        }

        resourceMonitoringLogger.log(
            "ResourceMonitor(frame \(frame.frameID().toUInt64()))::The frame exceeds the network usage threshold: used \(networkUsage)"
        )
        didExceedNetworkUsageThreshold(frame)
    }

    /// How much of its network usage threshold the frame has used: critical once past it or overflowed.
    @cxx
    @implementation
    public func networkUsageLevel() -> UsageLevel {
        if m_networkUsage.hasOverflowed() {
            return .Critical
        }
        let networkUsageValue: Int = m_networkUsage.value()
        let networkUsage = UInt(bitPattern: networkUsageValue)
        let networkUsageThreshold = UInt(bitPattern: m_networkUsageThreshold)
        if networkUsage > networkUsageThreshold {
            return .Critical
        }
        if networkUsage == 0 {
            return .Empty
        }

        let percentage = UInt32(100.0 * Double(networkUsage) / Double(networkUsageThreshold))
        switch percentage {
        case ...UInt32(UsageLevel.Low.rawValue):
            return .Low
        case ...UInt32(UsageLevel.Medium.rawValue):
            return .Medium
        case ...UInt32(UsageLevel.High.rawValue):
            return .High
        default:
            return .Critical
        }
    }
}

/// `string.utf8()` as a log line shows it: its characters, each unpaired surrogate as U+FFFD.
func resourceMonitorLogString(_ string: borrowing WTF.String) -> Swift.String {
    resourceMonitorLogString(URLCharacters(string: string))
}

/// `resourceMonitorLogString(_:)` of the string whose characters these are, a null string's being nil.
func resourceMonitorLogString(_ characters: URLCharacters?) -> Swift.String {
    switch characters {
    case nil:
        ""
    case .latin1(let characters):
        Swift.String(Swift.String.UnicodeScalarView(characters.map { Unicode.Scalar($0) }))
    case .utf16(let units):
        Swift.String(decoding: units, as: Unicode.UTF16.self)
    }
}
