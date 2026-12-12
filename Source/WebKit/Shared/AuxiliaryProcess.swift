// Copyright (C) 2010 Apple Inc. All rights reserved.
// Copyright (C) 2017-2020 Apple Inc. All rights reserved.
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

// The members of AuxiliaryProcess that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its protected and
// private members are visible here and nowhere else in Swift.

#if WTF_PLATFORM_COCOA
import Darwin
import Foundation
#endif
#if WTF_PLATFORM_MAC
private import pal.spi.mac.HIServicesSPI
#endif
import WebKit_Internal

extension WebKit.AuxiliaryProcess {
    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        // Stop the run loop for GTK and WPE to ensure a normal exit, since stopRunLoop()
        // releases resources like EGL displays before the process exits.
        #if WTF_PLATFORM_GTK || WTF_PLATFORM_WPE
        dispatchStopRunLoop()
        #else
        WTF.terminateProcess(EXIT_SUCCESS)
        #endif
    }

    @cxx
    @implementation
    func enableIPCSendOnCallingThread() {
        IPC.Connection.enableSendOnCallingThread()
    }

    @cxx
    @implementation
    func disableTermination() {
        m_terminationCounter &+= 1
    }

    @cxx
    @implementation
    func messageSenderDestinationID() -> UInt64 {
        0
    }

    @cxx
    @implementation
    func enableTermination() {
        assert(m_terminationCounter > 0)
        m_terminationCounter &-= 1

        if m_terminationCounter != 0 || m_isInShutDown {
            return
        }

        if shouldTerminate() {
            self.terminate()
        }
    }

    @cxx
    @implementation
    func setProcessSuppressionEnabled(_ enabled: Bool) {
        if enabled {
            // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:129
            unsafe m_processSuppressionDisabled.stop()
        } else {
            // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:131
            unsafe m_processSuppressionDisabled.start()
        }
    }

    @cxx
    @implementation
    func removeMessageReceiver(_ name: IPC.ReceiverName, _ destinationID: UInt64) {
        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:184
        unsafe m_messageReceiverMap.removeMessageReceiver(name, destinationID)
    }

    @cxx
    @implementation
    func removeMessageReceiver(_ name: IPC.ReceiverName) {
        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:189
        unsafe m_messageReceiverMap.removeMessageReceiver(name)
    }

    @cxx
    @implementation
    func stopRunLoop() {
        platformStopRunLoop()
    }

    /// Called on the main thread, the parent connection's dispatcher: by enableTermination() and shutDown(), and by the
    /// WebProcess and NetworkProcess overrides.
    @cxx
    @implementation
    func terminate() {
        // Safety: parentProcessConnection() is unsafe to call; a null connection traps.
        guard unsafe parentProcessConnection()?.invalidate() != nil else { // U5(dispatcher): terminate() runs on the main thread
            fatalError()
        }

        self.stopRunLoop()
    }

    @cxx
    @implementation
    func shutDown() {
        let wasInShutDown = m_isInShutDown
        m_isInShutDown = true
        defer { m_isInShutDown = wasInShutDown }
        self.terminate()
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    func increaseFileDescriptorLimit() {
        let (getLimitCode, currentLimits) = currentFileDescriptorLimits()
        if getLimitCode != 0 {
            WebKit.LogChannel.Process().releaseLog.error("Could not getrlimit(RLIMIT_NOFILE): \(getLimitCode)")
            return
        }

        let (sysctlCode, maxFilesPerProc) = maxFilesPerProcess()
        if sysctlCode != 0 {
            WebKit.LogChannel.Process().releaseLog.error("Could not get KERN_MAXFILESPERPROC: \(sysctlCode)")
            return
        }

        // Set the fd limit to 2560, which is the magic number used by several other frameworks. The
        // default on macOS is 256 (see `launchctl limit`).
        var newLimits = currentLimits
        newLimits.rlim_cur = min(2560, currentLimits.rlim_max, rlim_t(truncatingIfNeeded: maxFilesPerProc))

        if newLimits.rlim_cur < currentLimits.rlim_cur {
            let proposed = newLimits.rlim_cur
            let current = currentLimits.rlim_cur
            let log = WebKit.LogChannel.Process().releaseLog
            log.error("Could not increase fd limit: proposed limit \(proposed) is less than current limit \(current)")
            return
        }

        let setLimitCode = setFileDescriptorLimits(newLimits)
        if setLimitCode != 0 {
            WebKit.LogChannel.Process().releaseLog.error("Could not setrlimit(RLIMIT_NOFILE): \(setLimitCode)")
        }
    }

    @cxx
    @implementation
    static func isSystemWebKit() -> Bool {
        isSystemWebKitCached
    }

    @cxx
    @implementation
    func parentProcessHasEntitlement(_ entitlement: WTF.ASCIILiteral) -> Bool {
        // C++: Source/WebKit/Shared/Cocoa/AuxiliaryProcessCocoa.mm:279
        WTF.hasEntitlement(parentProcessConnection().retainedXPCConnection(), entitlement)
    }

    @cxx
    @implementation
    func setApplicationIsDaemon() {
        #if WTF_PLATFORM_MAC
        // Having a window server connection in this process would result in spin logs (<rdar://problem/13239119>).
        let error = SetApplicationIsDaemon(true)
        assert(error == noErr)
        #elseif WTF_PLATFORM_MACCATALYST
        CGSSetDenyWindowServerConnections(true)
        #endif
    }
    #endif

    @cxx
    @implementation
    func initializeConnection(_ connection: IPC.Connection?) {
        #if os(Linux) && USE_GLIB
        // When bubblewrap sandbox is used isInsideFlatpak() also returns true in the web process.
        if WTF.isInsideFlatpak() {
            connection?.sendCredentials()
        }
        #endif
    }

    @cxx
    @implementation
    func initialize(_ argument: WebKit.AuxiliaryProcessInitializationParametersArgument) {
        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:80
        var parameters = unsafe argument.take()
        let traceScope = WTF.TraceScope(ProcessInitializeStart, ProcessInitializeEnd, 0, 0, 0, 0)
        defer { withExtendedLifetime(traceScope) {} }

        WTF.RefCountDebuggerBase.enableThreadingChecksGlobally()

        #if WTF_PLATFORM_COCOA
        // On Cocoa platforms, setAuxiliaryProcessType() is called in XPCServiceInitializer().
        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:88
        assert(unsafe WTF.processType().value == parameters.processType)
        #else
        unsafe WTF.setAuxiliaryProcessType(parameters.processType)
        #endif

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:93
        guard let processIdentifier = unsafe parameters.processIdentifier.value else {
            fatalError("Unable to initialize child process without a WebCore process identifier")
        }
        WebCore.Process.setIdentifier(processIdentifier)

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:96
        unsafe platformInitialize(parameters)

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:80 (initialize; its lines 98-99 are kept in the C++ helper initializeSandbox(parameters))
        unsafe initializeSandbox(parameters)

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:101
        unsafe initializeProcess(parameters)

        WebKit.AuxiliaryProcess.initializeProcessLogChannels()

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:109
        unsafe initializeProcessName(parameters)

        // In WebKit2, only the UI process should ever be generating certain identifiers.
        PAL.SessionID.enableGenerationProtection()
        WebKit.WebPageProxyIdentifier.enableGenerationProtection()

        // C++: Source/WebKit/Shared/AuxiliaryProcess.cpp:80 (initialize; its lines 115-118 are kept in the C++ helper openClientConnection(&parameters))
        unsafe openClientConnection(&parameters)
    }

    #if WTF_PLATFORM_MAC
    @cxx
    @implementation
    static func disableDowngradeToLayoutManager() {
        let defaults = UserDefaults.standard
        var arguments = defaults.volatileDomain(forName: UserDefaults.argumentDomain)
        arguments["NSTextViewAllowsDowngradeToLayoutManager"] = false
        defaults.setVolatileDomain(arguments, forName: UserDefaults.argumentDomain)
    }
    #endif
}

#if WTF_PLATFORM_COCOA
// Out-parameters point to locals alive for the call and are read back at once.
private func currentFileDescriptorLimits() -> (code: Int32, limits: rlimit) {
    var limits = rlimit()
    // Safety: limits is a live local, which getrlimit writes.
    let code = unsafe getrlimit(RLIMIT_NOFILE, &limits)
    return (code, limits)
}

// mib has the 2 elements namelen says, and length is the size of the Int32 it writes.
private func maxFilesPerProcess() -> (code: Int32, value: Int32) {
    var mib: [Int32] = [CTL_KERN, KERN_MAXFILESPERPROC]
    var maxFilesPerProc: Int32 = 0
    var length = MemoryLayout<Int32>.size
    // Safety: mib has the 2 elements passed, and length is the size of maxFilesPerProc, which is a live local.
    let code = unsafe sysctl(&mib, 2, &maxFilesPerProc, &length, nil, 0)
    return (code, maxFilesPerProc)
}

// The pointer is to a local copy alive for the call.
private func setFileDescriptorLimits(_ limits: rlimit) -> Int32 {
    var newLimits = limits
    // Safety: newLimits is a live local copy, which setrlimit only reads.
    return unsafe setrlimit(RLIMIT_NOFILE, &newLimits)
}

// dyld owns the image path while the image is loaded. String(validatingCString:) copies it; like NSString, nil if not UTF-8.
private func systemWebKitImagePath() -> String? {
    // Safety: class_getImageName takes a class and returns a path that dyld owns while the image is loaded.
    guard let imagePath = unsafe class_getImageName(WKWebView.self) else {
        return nil
    }
    // Safety: the path is NUL-terminated, as dyld stores it, and String copies it at once.
    return unsafe String(validatingCString: imagePath)
}

// Compares code units, as NSString's hasPrefix: does, not Swift's canonical equivalence.
private func isSystemWebKitImage() -> Bool {
    guard let path = systemWebKitImagePath() else {
        return false
    }
    #if HAVE_READ_ONLY_SYSTEM_VOLUME
    if path.utf16.starts(with: "/Library/Apple/System/".utf16) {
        return true
    }
    #endif
    return path.utf16.starts(with: WTF.FileSystemImpl.systemDirectoryPath().utf16)
}

private let isSystemWebKitCached = isSystemWebKitImage()
#endif
