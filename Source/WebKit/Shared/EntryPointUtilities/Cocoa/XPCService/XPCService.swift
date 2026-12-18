// Copyright (C) 2013-2025 Apple Inc. All rights reserved.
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

import Darwin
import Foundation
import Synchronization
import WebKit_Internal
import WebCore_Private
import XPC
#if WTF_PLATFORM_IOS_FAMILY
// Declares _set_user_dir_suffix, which Darwin's module doesn't export on Mac Catalyst.
private import pal.spi.cocoa.CoreServicesSPI
#endif

#if ENABLE_CLOSE_WEBCONTENT_XPC_CONNECTION_POST_LAUNCH
private let isWebProcess = Atomic<Bool>(false)
#endif

private let overrideLanguagesFromBootstrap = Mutex<[String?]>([])

private func sameBytes(_ a: String, _ b: String) -> Bool {
    a.utf8.elementsEqual(b.utf8)
}

// Safety: each XPC string is NUL-terminated and String copies it at once while withExtendedLifetime(dictionary)
// keeps the backing dictionary alive, and each key is a Swift string bridged for the call.
private func dictionaryString(_ dictionary: xpc_object_t, _ key: String) -> String? {
    withExtendedLifetime(dictionary) {
        // Safety: see the comment above the function.
        guard let characters = unsafe xpc_dictionary_get_string(dictionary, key) else { return nil }
        // Safety: see above.
        return unsafe String(validatingCString: characters)
    }
}

// Safety: the pointer is a NUL-terminated string that String copies at once while withExtendedLifetime(value)
// keeps `value` alive.
// Nil, as xpcStringGetString's null String is, for a value that is not a string and for bytes that are not valid UTF-8.
private func stringValue(_ value: xpc_object_t) -> String? {
    withExtendedLifetime(value) {
        // Safety: see the comment above the function.
        guard let characters = unsafe xpc_string_get_string_ptr(value) else { return nil }
        // Safety: see above.
        return unsafe String(validatingCString: characters)
    }
}

// Safety: the key is a Swift string bridged to a C string for the call.
private func dictionaryBool(_ dictionary: xpc_object_t, _ key: String) -> Bool {
    // Safety: see the comment above the function.
    unsafe xpc_dictionary_get_bool(dictionary, key)
}

// Safety: the key is a Swift string bridged to a C string for the call.
private func dictionaryValue(_ dictionary: xpc_object_t, _ key: String) -> xpc_object_t? {
    // Safety: see the comment above the function.
    unsafe xpc_dictionary_get_value(dictionary, key)
}

// Safety: the key is a Swift string bridged to a C string for the call.
private func duplicatedDescriptor(_ dictionary: xpc_object_t, _ key: String) -> Int32 {
    // Safety: see the comment above the function.
    unsafe xpc_dictionary_dup_fd(dictionary, key)
}

// Safety: the key and value are string literals bridged to C strings for the call.
private func sendProcessFinishedLaunching(for event: xpc_object_t) {
    guard let reply = xpc_dictionary_create_reply(event), let connection = xpc_dictionary_get_remote_connection(event) else {
        fatalError("The bootstrap message has no reply or no remote connection")
    }
    // Safety: see the comment above the function.
    unsafe xpc_dictionary_set_string(reply, "message-name", "process-finished-launching")
    xpc_connection_send_message(connection, reply)
}

private enum EventKind {
    case dictionary
    case other(typeName: String, exitReason: String?)
}

// Safety: the type pointer is XPC's, which is never freed, and is only compared and named at once; its name is a
// NUL-terminated string that String copies.
private func eventKind(_ event: xpc_object_t) -> EventKind {
    // Safety: see the comment above the function.
    let type = unsafe xpc_get_type(event)
    // Safety: see above.
    if unsafe type == XPC_TYPE_DICTIONARY {
        return .dictionary
    }
    var exitReason: String?
    // Safety: see above.
    if unsafe type == XPC_TYPE_ERROR {
        if event === XPC_ERROR_CONNECTION_INVALID {
            exitReason = "XPC_ERROR_CONNECTION_INVALID"
        } else if event === XPC_ERROR_TERMINATION_IMMINENT {
            exitReason = "XPC_ERROR_TERMINATION_IMMINENT"
        }
    }
    // Safety: see above.
    return .other(typeName: unsafe String(cString: xpc_type_get_name(type)), exitReason: exitReason)
}

private func exitFromMainRunLoop() {
    RunLoop.main.perform {
        WTF.exitProcess(EXIT_FAILURE)
    }
}

private func stageOverrideLanguagesForMainThread(_ languages: [String?]) {
    overrideLanguagesFromBootstrap.withLock {
        precondition($0.isEmpty)
        $0 = languages
    }
}

private func languageList(_ languages: [String?]) -> String {
    languages.map { $0 ?? "" }.joined(separator: ", ")
}

private func setAppleLanguagesPreference() {
    let languages = overrideLanguagesFromBootstrap.withLock { $0 }
    if languages.isEmpty {
        return
    }
    WebKit.LogChannel.Language().debugLog.log("Overriding user prefered language: [\(languageList(languages))]")
    var vector = WebCore.SecurityPoliciesStringVector()
    for language in languages {
        vector.append(consuming: language.map { WTF.String(fromUTF8: $0) } ?? WTF.String())
    }
    WTF.overrideUserPreferredLanguages(vector)
}

private func initializeCFPrefs() {
    #if ENABLE_CFPREFS_DIRECT_MODE
    // Enable CFPrefs direct mode to avoid unsuccessfully attempting to connect to the daemon and getting blocked by the sandbox.
    _CFPrefsSetDirectModeEnabled(true)
    _CFPrefsSetReadOnly(true)
    #endif
}

private func initializeLogd(_ disableLogging: Bool, _ connection: xpc_connection_t) {
    #if ENABLE_LOGD_BLOCKING_IN_WEBCONTENT
    if disableLogging {
        WebKit.disableLogdAndInitializeLaunchLogHook(connection)
    }
    #else
    // Log a long message to make sure the XPC connection to the log daemon for oversized messages is opened.
    // This is needed to block launchd after the WebContent process has launched, since access to launchd is
    // required when opening new XPC connections.
    let stringWithSpaces = String(repeating: " ", count: 1023)
    WebKit.LogChannel.Process().releaseLog.log("Initialized logd \(stringWithSpaces)")
    #endif
}

// Safety: the suffix is bridged to a C string for the call, nil being the null pointer the C++ passes for a null String,
// and confstr with a nil buffer and length 0 only returns a size.
private func setUserDirSuffix(_ suffix: String?) {
    #if WTF_PLATFORM_IOS_FAMILY
    // Safety: see the comment above the function.
    if unsafe _set_user_dir_suffix(suffix) {
        WebKit.LogChannel.IPC().releaseLog.log("Successfully set temp dir")
        // Safety: see above.
        unsafe confstr(_CS_DARWIN_USER_TEMP_DIR, nil, 0)
        return
    }
    WebKit.LogChannel.IPC().releaseLog.error("Failed to set temp dir: errno = \(errno)")
    #endif
}

#if WTF_PLATFORM_IOS_FAMILY
// Safety: xpc_dictionary_apply passes each key as a NUL-terminated string valid for the call, and each value is a string object.
private func setEnvironmentVariables(_ variables: xpc_object_t) {
    // Safety: see the comment above the function.
    unsafe xpc_dictionary_apply(variables) { key, value in
        withExtendedLifetime(value) {
            // Safety: key is the NUL-terminated string that the apply passes, and withExtendedLifetime(value) keeps
            // the string object alive across setenv().
            if let valueString = unsafe xpc_string_get_string_ptr(value) {
                unsafe setenv(key, valueString, 1)
            }
        }
        return true
    }
}
#endif

private func stageOverrideLanguages(_ languages: xpc_object_t) {
    var newLanguages: [String?] = []
    autoreleasepool {
        _ = xpc_array_apply(languages) { _, value in
            newLanguages.append(stringValue(value))
            return true
        }
    }
    WebKit.LogChannel.Language().debugLog.log("Bootstrap message contains OverrideLanguages: [\(languageList(newLanguages))]")
    stageOverrideLanguagesForMainThread(newLanguages)
}

private func redirect(_ descriptor: Int32, to standardDescriptor: Int32) {
    if descriptor != -1 {
        dup2(descriptor, standardDescriptor)
    }
}

private func bootstrap(_ event: xpc_object_t, _ peer: xpc_connection_t) {
    WTF.initialize()

    let disableLogging = dictionaryBool(event, "disable-logging")
    initializeLogd(disableLogging, peer)

    if let languages = dictionaryValue(event, "OverrideLanguages") {
        stageOverrideLanguages(languages)
    } else {
        WebKit.LogChannel.Language().debugLog.log("Bootstrap message does not contain OverrideLanguages")
    }

    #if WTF_PLATFORM_IOS_FAMILY
    if let containerEnvironmentVariables = dictionaryValue(event, "ContainerEnvironmentVariables") {
        setEnvironmentVariables(containerEnvironmentVariables)
    }
    #endif

    guard let serviceName = dictionaryString(event, "service-name") else {
        WebKit.LogChannel.IPC().releaseLog.error("XPCServiceEventHandler: 'service-name' is not present in the XPC dictionary")
        return
    }

    #if USE_EXTENSIONKIT
    let uiProcessName = dictionaryString(event, "ui-process-name")
    #endif

    // The service names are WebKitServiceNames.h's, which no module that Swift imports includes.
    let service: WebKit.XPCServiceKind
    if serviceName.utf8.starts(with: "com.apple.WebKit.WebContent".utf8) {
        #if ENABLE_CLOSE_WEBCONTENT_XPC_CONNECTION_POST_LAUNCH
        isWebProcess.store(true, ordering: .relaxed)
        #endif
        #if USE_EXTENSIONKIT
        setUserDirSuffix(uiProcessName)
        #else
        setUserDirSuffix("com.apple.WebKit.WebContent")
        #endif
        service = .WebContent
    } else if sameBytes(serviceName, "com.apple.WebKit.Networking") {
        setUserDirSuffix("com.apple.WebKit.Networking")
        service = .Network
    } else if sameBytes(serviceName, "com.apple.WebKit.GPU") {
        #if USE_EXTENSIONKIT
        setUserDirSuffix(uiProcessName)
        #else
        setUserDirSuffix("com.apple.WebKit.GPU")
        #endif
        service = .GPU
    } else if sameBytes(serviceName, "com.apple.WebKit.Model") {
        service = .Model
    } else {
        WebKit.LogChannel.IPC().releaseLog.error("XPCServiceEventHandler: Unexpected 'service-name': \(serviceName, privacy: .public)")
        return
    }

    let webKitBundle =
        CFBundleGetBundleWithIdentifier("com.apple.WebKit" as CFString)
        ?? CFBundleCreate(
            nil,
            CFURLCreateWithFileSystemPath(nil, "/System/Library/Frameworks/WebKit.framework" as CFString, .cfurlposixPathStyle, true)
        )
    let initializerName: WTF.ASCIILiteral
    switch service {
    case .WebContent: initializerName = WebKit.webContentServiceInitializerName
    case .Network: initializerName = WebKit.networkServiceInitializerName
    case .GPU: initializerName = WebKit.gpuServiceInitializerName
    case .Model: initializerName = WebKit.modelServiceInitializerName
    // XPCServiceKind is a C++ enum, so Swift can hold a value outside the four.
    default: fatalError("Unknown XPC service kind")
    }
    guard let initializerFunction = WebKit.xpcServiceInitializerFunction(webKitBundle, initializerName) else {
        exitFromMainRunLoop()
        return
    }

    sendProcessFinishedLaunching(for: event)

    redirect(duplicatedDescriptor(event, "stdout"), to: STDOUT_FILENO)
    redirect(duplicatedDescriptor(event, "stderr"), to: STDERR_FILENO)

    let initializeOnMainThread = {
        WTF.initializeMainThread()

        initializeCFPrefs()
        #if WTF_PLATFORM_MAC || WTF_PLATFORM_MACCATALYST
        WebKit.checkFrameworkVersion(event)
        #endif
        initializerFunction(peer, event)

        setAppleLanguagesPreference()
    }
    DispatchQueue.main.sync(execute: initializeOnMainThread)
}

private func handle(_ event: xpc_object_t, from peer: xpc_connection_t) {
    switch eventKind(event) {
    case .dictionary:
        break
    case .other(let typeName, let exitReason):
        WebKit.LogChannel.IPC().releaseLog
            .error(
                "XPCServiceEventHandler: Received unexpected XPC event type: \(typeName, privacy: .public)"
            )
        if let exitReason {
            WebKit.LogChannel.IPC().releaseLog.fault("Exiting: Received XPC event type: \(exitReason, privacy: .public)")
            #if ENABLE_CLOSE_WEBCONTENT_XPC_CONNECTION_POST_LAUNCH
            if isWebProcess.load(ordering: .relaxed) {
                return
            }
            #endif
            // FIXME: Handle this case more gracefully.
            exitFromMainRunLoop()
        }
        return
    }

    guard let messageName = dictionaryString(event, "message-name") else {
        WebKit.LogChannel.IPC().releaseLog.error("XPCServiceEventHandler: 'message-name' is not present in the XPC dictionary")
        return
    }
    if sameBytes(messageName, "bootstrap") {
        bootstrap(event, peer)
        return
    }

    WebKit.handleXPCEndpointMessage(event, WTF.String(fromUTF8: messageName))
}

@_expose(Cxx)
func xpcServiceEventHandler(_ peer: xpc_connection_t) {
    xpc_connection_set_target_queue(peer, DispatchQueue.global(qos: .default))
    xpc_connection_set_event_handler(peer) { event in
        handle(event, from: peer)
    }
    xpc_connection_resume(peer)
}
