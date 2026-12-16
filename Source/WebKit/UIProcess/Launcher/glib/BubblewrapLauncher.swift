// Copyright (C) 2018 Igalia S.L.
// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
// Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public
// License along with this library. If not, see <http://www.gnu.org/licenses/>.

#if ENABLE_BUBBLEWRAP_SANDBOX

#if canImport(Glibc)
internal import Glibc
#endif
internal import Synchronization
internal import WebKit_Internal
internal import wtf

private struct BubblewrapCache {
    var remoteInspectorEnabled: Bool?
    var enableDebugPermissions: Bool?
    var flatpakInfoData: Swift.String?
}

private let bubblewrapCache = Mutex(BubblewrapCache())

private enum BindFlags {
    case readOnly
    case readWrite
    case device
}

private func getEnv(_ name: Swift.String) -> Swift.String? {
    let value = WebKit.launcherGetEnv(WTF.String(fromUTF8: name))
    if value.isNull() {
        return nil
    }
    return value.description
}

private func environmentVariableValue(_ name: Swift.String, defaultValue: Swift.String) -> Swift.String {
    getEnv(name) ?? defaultValue
}

private func remoteInspectorEnabled() -> Bool {
    if let cached = bubblewrapCache.withLock({ $0.remoteInspectorEnabled }) {
        return cached
    }
    let env = getEnv("WEBKIT_INSPECTOR_SERVER")
    let enabled = env != nil && !(env?.isEmpty ?? true)
    bubblewrapCache.withLock { $0.remoteInspectorEnabled = enabled }
    return enabled
}

private func enableDebugPermissions() -> Bool {
    if let cached = bubblewrapCache.withLock({ $0.enableDebugPermissions }) {
        return cached
    }
    let enabled = getEnv("WEBKIT_ENABLE_DEBUG_PERMISSIONS_IN_SANDBOX") == "1"
    bubblewrapCache.withLock { $0.enableDebugPermissions = enabled }
    return enabled
}

private func joinPath(_ directory: Swift.String, _ component: Swift.String) -> Swift.String {
    if directory.isEmpty {
        return component
    }
    if component.isEmpty {
        return directory
    }
    var base = directory
    while base.count > 1 && base.hasSuffix("/") {
        base.removeLast()
    }
    var child = component
    while child.hasPrefix("/") {
        child.removeFirst()
    }
    if base == "/" {
        return "/\(child)"
    }
    return "\(base)/\(child)"
}

private func isASCIIDigitByte(_ byte: UInt8) -> Bool {
    byte >= 0x30 && byte <= 0x39
}

private func bindSymlinksRealPath(
    _ args: inout [Swift.String],
    _ path: Swift.String,
    bindOption: Swift.String = "--ro-bind"
) {
    let realPath = WTF.FileSystemImpl.realPath(WTF.String(fromUTF8: path)).description
    if path != realPath {
        args.append(contentsOf: [bindOption, realPath, realPath])
    }
}

private func bindIfExists(
    _ args: inout [Swift.String],
    _ path: Swift.String,
    _ bindFlags: BindFlags = .readOnly
) {
    if path.isEmpty {
        return
    }

    let bindType: Swift.String
    switch bindFlags {
    case .device:
        bindType = "--dev-bind-try"
    case .readOnly:
        bindType = "--ro-bind-try"
    case .readWrite:
        bindType = "--bind-try"
    }

    // Canonicalize the source path, otherwise a symbolic link could
    // point to a location outside of the namespace.
    bindSymlinksRealPath(&args, path, bindOption: bindType)

    // As /etc is exposed wholesale, do not layer extraneous bind
    // directives on top, which could fail in the presence of symbolic
    // links.
    if !path.hasPrefix("/etc/") {
        args.append(contentsOf: [bindType, path, path])
    }
}

private func bindPathVar(_ args: inout [Swift.String], _ varname: Swift.String) -> Bool {
    guard let pathValue = getEnv(varname) else {
        return false
    }

    for part in pathValue.split(separator: ":", omittingEmptySubsequences: false) {
        bindIfExists(&args, Swift.String(part))
    }

    return true
}

#if WTF_PLATFORM_X11
private func bindX11(_ args: inout [Swift.String], homeDir: Swift.String) {
    if let display = getEnv("DISPLAY") {
        let bytes = Array(display.utf8)
        if bytes.count >= 2 && bytes[0] == 0x3A && isASCIIDigitByte(bytes[1]) {
            var displayNumberEnd = 1
            while displayNumberEnd < bytes.count && isASCIIDigitByte(bytes[displayNumberEnd]) {
                displayNumberEnd += 1
            }
            let displayString = Swift.String(decoding: bytes[1..<displayNumberEnd], as: UTF8.self)
            bindIfExists(&args, "/tmp/.X11-unix/X\(displayString)", .readWrite)
        }
    }

    if let xauth = getEnv("XAUTHORITY") {
        bindIfExists(&args, xauth)
    } else {
        bindIfExists(&args, joinPath(homeDir, ".Xauthority"))
    }
}
#endif

#if WTF_PLATFORM_WAYLAND
private func bindWayland(_ args: inout [Swift.String], userRuntimeDir: Swift.String) {
    let display = getEnv("WAYLAND_DISPLAY") ?? "wayland-0"
    bindIfExists(&args, joinPath(userRuntimeDir, display), .readWrite)
}
#endif

private func bindPulse(
    _ args: inout [Swift.String],
    userRuntimeDir: Swift.String,
    userConfigDir: Swift.String,
    homeDir: Swift.String
) {
    // FIXME: The server can be defined in config files we'd have to parse.
    // They can also be set as X11 props but that is getting a bit ridiculous.
    if let pulseServer = getEnv("PULSE_SERVER") {
        if pulseServer.hasPrefix("unix:") {
            bindIfExists(&args, Swift.String(pulseServer.dropFirst(5)), .readWrite)
        }
        // else it uses tcp
    } else {
        bindIfExists(&args, joinPath(userRuntimeDir, "pulse"), .readWrite)
    }

    if let pulseConfig = getEnv("PULSE_CLIENTCONFIG") {
        bindIfExists(&args, pulseConfig)
    }

    bindIfExists(&args, joinPath(userConfigDir, "pulse"))
    bindIfExists(&args, joinPath(homeDir, ".pulse"))
    bindIfExists(&args, joinPath(homeDir, ".asoundrc"))

    // Pulseaudio service ran as system daemon, allows multi-user setups
    bindIfExists(&args, "/run/pulse", .readWrite)

    // This is the ultimate fallback to raw ALSA
    bindIfExists(&args, "/dev/snd", .device)
}

private func bindSndio(_ args: inout [Swift.String], homeDir: Swift.String) {
    bindIfExists(&args, "/tmp/sndio", .readWrite)

    #if canImport(Glibc)
    let uid = getuid()
    bindIfExists(&args, "/tmp/sndio-\(uid)", .readWrite)
    #endif

    bindIfExists(&args, joinPath(homeDir, ".sndio"), .readWrite)
}

private func bindFonts(
    _ args: inout [Swift.String],
    userConfigDir: Swift.String,
    homeDir: Swift.String,
    userDataDir: Swift.String,
    userCacheDir: Swift.String,
    systemDataDirs: [Swift.String]
) {
    // Configs can include custom dirs but then we have to parse them...
    bindIfExists(&args, joinPath(userConfigDir, "fontconfig"))
    bindIfExists(&args, joinPath(homeDir, ".fontconfig"))
    bindIfExists(&args, joinPath(userCacheDir, "fontconfig"), .readWrite)
    bindIfExists(&args, joinPath(homeDir, ".fonts.conf"))
    bindIfExists(&args, joinPath(userConfigDir, ".fonts.conf.d"))
    bindIfExists(&args, joinPath(userDataDir, "fonts"))
    bindIfExists(&args, joinPath(homeDir, ".fonts"))
    for dataDir in systemDataDirs {
        bindIfExists(&args, joinPath(dataDir, "fonts"))
    }
    bindIfExists(&args, "/var/cache/fontconfig") // Used by Debian.
}

#if WTF_PLATFORM_GTK
private func bindGtkData(
    _ args: inout [Swift.String],
    userConfigDir: Swift.String,
    userDataDir: Swift.String,
    homeDir: Swift.String
) {
    bindIfExists(&args, joinPath(userConfigDir, "gtk-3.0"))
    bindIfExists(&args, joinPath(userDataDir, "themes"))
    bindIfExists(&args, joinPath(homeDir, ".themes"))
    bindIfExists(&args, joinPath(homeDir, ".icons"))
}
#endif

private func bindGStreamerData(_ args: inout [Swift.String], userCacheDir: Swift.String) {
    if !bindPathVar(&args, "GST_PLUGIN_PATH_1_0") {
        _ = bindPathVar(&args, "GST_PLUGIN_PATH")
    }

    if !bindPathVar(&args, "GST_PLUGIN_SYSTEM_PATH_1_0") {
        _ = bindPathVar(&args, "GST_PLUGIN_SYSTEM_PATH")
    }

    // The plugin scanner needs write permissions in the parent directory of GST_REGISTRY in order to
    // write the registry file.
    let defaultRegistryPath = joinPath(userCacheDir, "gstreamer-1.0")
    let registryPath = environmentVariableValue("GST_REGISTRY", defaultValue: defaultRegistryPath)
    let registryDir = WTF.FileSystemImpl.parentPath(WTF.String(fromUTF8: registryPath)).description
    bindIfExists(&args, registryDir, .readWrite)

    _ = bindPathVar(&args, "GST_PRESET_PATH")

    // GST_DEBUG_FILE points to an absolute file path, so we need write permissions for its parent directory.
    if let debugFilePath = getEnv("GST_DEBUG_FILE") {
        let parentDir = WTF.FileSystemImpl.parentPath(WTF.String(fromUTF8: debugFilePath)).description
        bindIfExists(&args, parentDir, .readWrite)
    }

    // GST_DEBUG_DUMP_DOT_DIR might not exist when the application starts, so we need write
    // permissions for its parent directory.
    if let dotDir = getEnv("GST_DEBUG_DUMP_DOT_DIR") {
        let parentDir = WTF.FileSystemImpl.parentPath(WTF.String(fromUTF8: dotDir)).description
        bindIfExists(&args, parentDir, .readWrite)
    }

    // /usr/lib is already added so this is only required for other dirs.
    let scannerPath = environmentVariableValue(
        "GST_PLUGIN_SCANNER",
        defaultValue: "/usr/libexec/gstreamer-1.0/gst-plugin-scanner"
    )
    let installPluginsHelperPath = environmentVariableValue(
        "GST_INSTALL_PLUGINS_HELPER",
        defaultValue: "/usr/libexec/gstreamer-1.0/gst-install-plugins-helper"
    )
    let ptpHelperPath = environmentVariableValue(
        "GST_PTP_HELPER",
        defaultValue: "/usr/libexec/gstreamer-1.0/gst-ptp-helper"
    )

    // Workaround for UsrMerge systems, where /lib64 on host is a symlink and bwrap doesn't handle this.
    // See also https://gitlab.freedesktop.org/gstreamer/gstreamer/-/issues/2877#note_2042004
    bindIfExists(&args, "/lib64/../libexec/gstreamer-1.0/gst-plugin-scanner")
    bindIfExists(&args, "/lib64/../libexec/gstreamer-1.0/gst-ptp-helper")

    bindIfExists(&args, scannerPath)
    bindIfExists(&args, installPluginsHelperPath)
    bindIfExists(&args, ptpHelperPath)

    // Since GStreamer 1.28.0 software video decoders are likely to use a udmabuf allocator, so
    // allow access to the corresponding device in the sandbox. Note: We are in the UIProcess so a
    // runtime GStreamer version check is not wanted here.
    args.append(contentsOf: ["--dev-bind-try", "/dev/udmabuf", "/dev/udmabuf"])
}

private func bindOpenGL(_ args: inout [Swift.String]) {
    args.append(contentsOf: [
        "--dev-bind-try", "/dev/dri", "/dev/dri",
        // Mali
        "--dev-bind-try", "/dev/mali", "/dev/mali",
        "--dev-bind-try", "/dev/mali0", "/dev/mali0",
        "--dev-bind-try", "/dev/umplock", "/dev/umplock",
        // Nvidia
        "--dev-bind-try", "/dev/nvidiactl", "/dev/nvidiactl",
        "--dev-bind-try", "/dev/nvidia0", "/dev/nvidia0",
        "--dev-bind-try", "/dev/nvidia", "/dev/nvidia",
        // Adreno
        "--dev-bind-try", "/dev/kgsl-3d0", "/dev/kgsl-3d0",
        "--dev-bind-try", "/dev/ion", "/dev/ion",
        // WSL2 (Mesa d3d12)
        "--dev-bind-try", "/dev/dxg", "/dev/dxg",
    ])
    #if WTF_PLATFORM_WPE
    args.append(contentsOf: [
        "--dev-bind-try", "/dev/fb0", "/dev/fb0",
        "--dev-bind-try", "/dev/fb1", "/dev/fb1",
    ])
    #endif
}

private func bindV4l(_ args: inout [Swift.String]) {
    args.append(contentsOf: ["--dev-bind-try", "/dev/v4l", "/dev/v4l"])

    let nodeNames = ["video", "media", "v4l-subdev"]
    let entries = WTF.FileSystemImpl.listDirectory(WTF.String(fromUTF8: "/dev"))
    for index in 0..<entries.size() {
        let fileName = entries[index].description
        var isV4LNode = false
        for nodeName in nodeNames where fileName.hasPrefix(nodeName) {
            let suffix = fileName.dropFirst(nodeName.count)
            if suffix.utf8.allSatisfy(isASCIIDigitByte) {
                isV4LNode = true
                break
            }
        }
        if !isV4LNode {
            continue
        }
        let path = joinPath("/dev", fileName)
        args.append(contentsOf: ["--dev-bind-try", path, path])
    }
}

private func indexAfterSubstring(_ haystack: Swift.String, _ needle: Swift.String) -> Swift.String.Index? {
    let needleCount = needle.count
    guard needleCount > 0 else {
        return haystack.startIndex
    }
    var current = haystack.startIndex
    while current < haystack.endIndex {
        if haystack[current...].hasPrefix(needle) {
            return haystack.index(current, offsetBy: needleCount)
        }
        current = haystack.index(after: current)
    }
    return nil
}

private func directoryContainingDBusSocket(
    _ dbusAddressString: Swift.String,
    cwd: Swift.String? = nil
) -> Swift.String? {
    guard dbusAddressString.hasPrefix("unix:") else {
        return nil
    }

    guard let pathStart = indexAfterSubstring(dbusAddressString, "path=") else {
        return nil
    }

    let afterPath = dbusAddressString[pathStart...]
    let pathEnd = afterPath.firstIndex(of: ",") ?? afterPath.endIndex
    let rawPath = Swift.String(afterPath[..<pathEnd])
    if rawPath.isEmpty {
        return nil
    }

    let absolutePath: Swift.String
    if rawPath.hasPrefix("/") {
        absolutePath = rawPath
    } else {
        let workingDirectory: Swift.String
        if let cwd {
            workingDirectory = cwd
        } else {
            let hostStrings = WebKit.bubblewrapHostStrings()
            workingDirectory = hostStrings.size() > 11 ? hostStrings[11].description : ""
        }
        absolutePath = joinPath(workingDirectory, rawPath)
    }

    var components: [Substring] = []
    for part in absolutePath.split(separator: "/", omittingEmptySubsequences: true) {
        if part == "." {
            continue
        }
        if part == ".." {
            if !components.isEmpty {
                components.removeLast()
            }
            continue
        }
        components.append(part)
    }

    if components.isEmpty {
        return nil
    }
    components.removeLast()
    if components.isEmpty {
        return "/"
    }
    return "/" + components.joined(separator: "/")
}

@_expose(Cxx)
@used
func bubblewrapSeccompRules() -> WebKit.LauncherStringVector {
    var rules: [(Swift.String, Swift.String, Swift.String)] = [
        ("syslog", "EPERM", ""),
        ("uselib", "EPERM", ""),
        ("acct", "EPERM", ""),
        ("modify_ldt", "EPERM", ""),
        ("quotactl", "EPERM", ""),
        ("add_key", "EPERM", ""),
        ("keyctl", "EPERM", ""),
        ("request_key", "EPERM", ""),
        ("move_pages", "EPERM", ""),
        ("mbind", "EPERM", ""),
        ("get_mempolicy", "EPERM", ""),
        ("set_mempolicy", "EPERM", ""),
        ("migrate_pages", "EPERM", ""),
        ("unshare", "EPERM", ""),
        ("setns", "EPERM", ""),
        ("mount", "EPERM", ""),
        ("umount", "EPERM", ""),
        ("umount2", "EPERM", ""),
        ("pivot_root", "EPERM", ""),
        ("chroot", "EPERM", ""),
        ("clone", "EPERM", "clone"),
        ("ioctl", "EPERM", "tiocsti"),
        ("ioctl", "EPERM", "tioclinux"),
        ("clone3", "ENOSYS", ""),
        ("open_tree", "ENOSYS", ""),
        ("move_mount", "ENOSYS", ""),
        ("fsopen", "ENOSYS", ""),
        ("fsconfig", "ENOSYS", ""),
        ("fsmount", "ENOSYS", ""),
        ("fspick", "ENOSYS", ""),
        ("mount_setattr", "ENOSYS", ""),
    ]

    if !enableDebugPermissions() {
        rules.append(("perf_event_open", "EPERM", ""))
        rules.append(("personality", "EPERM", ""))
        rules.append(("ptrace", "EPERM", ""))
    }

    var result = WebKit.LauncherStringVector()
    for (name, errnum, argKind) in rules {
        result.append(consuming: WTF.String(fromUTF8: name))
        result.append(consuming: WTF.String(fromUTF8: errnum))
        result.append(consuming: WTF.String(fromUTF8: argKind))
    }
    return result
}

// Translate a libseccomp error code into an error message. libseccomp
// mostly returns negative errno values such as -ENOMEM, but some
// standard errno values are used for non-standard purposes where their
// strerror() would be misleading.
@_expose(Cxx)
@used
func bubblewrapSeccompStrerror(_ negativeErrno: Int32) -> WTF.String {
    precondition(negativeErrno < 0, "Non-negative error value from libseccomp?")
    precondition(negativeErrno > Int32.min, "Out of range error value from libseccomp?")

    #if canImport(Glibc)
    let negEDOM = -EDOM
    let negEFAULT = -EFAULT
    let negECANCELED = -ECANCELED
    #else
    let negEDOM: Int32 = -33
    let negEFAULT: Int32 = -14
    let negECANCELED: Int32 = -125
    #endif

    switch negativeErrno {
    case negEDOM:
        return WTF.String(fromUTF8: "Architecture-specific failure")
    case negEFAULT:
        return WTF.String(fromUTF8: "Internal libseccomp failure (unknown syscall?)")
    case negECANCELED:
        return WTF.String(fromUTF8: "System failure beyond the control of libseccomp")
    default:
        // e.g. -ENOMEM: the result of strerror() is good enough
        return WTF.String()
    }
}

private func escapeGKeyFileValue(_ value: Swift.String) -> Swift.String {
    var escaped = ""
    escaped.reserveCapacity(value.utf8.count)
    var atStart = true
    for scalar in value.unicodeScalars {
        if atStart && scalar == " " {
            escaped += "\\s"
            continue
        }
        atStart = false
        switch scalar {
        case "\\":
            escaped += "\\\\"
        case "\n":
            escaped += "\\n"
        case "\r":
            escaped += "\\r"
        case "\t":
            escaped += "\\t"
        default:
            escaped.unicodeScalars.append(scalar)
        }
    }
    return escaped
}

@_expose(Cxx)
@used
func bubblewrapPrepareSpawnMetadata(
    _ pid: Int32,
    _ processIdentifier: UInt64,
    _ applicationID: consuming WTF.String,
    _ userRuntimeDir: consuming WTF.String
) -> WebKit.LauncherStringVector {
    let instanceID = "webkit-\(pid)-\(processIdentifier)"
    let runtimeDir = userRuntimeDir.description
    let baseDir =
        runtimeDir.hasSuffix("/")
        ? Swift.String(runtimeDir.dropLast())
        : runtimeDir
    let instancePath = "\(baseDir)/.flatpak/\(instanceID)"
    let bwrapInfoPath = "\(instancePath)/bwrapinfo.json"

    let flatpakInfoData: Swift.String
    if let cached = bubblewrapCache.withLock({ $0.flatpakInfoData }) {
        flatpakInfoData = cached
    } else {
        let escapedAppID = escapeGKeyFileValue(applicationID.description)
        let escapedInstanceID = escapeGKeyFileValue(instanceID)
        var content = "[Application]\nname=\(escapedAppID)\n\n[Instance]\ninstance-id=\(escapedInstanceID)\n"
        if remoteInspectorEnabled() {
            content += "\n[Context]\nshared=network;\n"
        }
        bubblewrapCache.withLock { $0.flatpakInfoData = content }
        flatpakInfoData = content
    }

    var result = WebKit.LauncherStringVector()
    result.append(consuming: WTF.String(fromUTF8: instancePath))
    result.append(consuming: WTF.String(fromUTF8: bwrapInfoPath))
    result.append(consuming: WTF.String(fromUTF8: flatpakInfoData))
    return result
}

private func bubblewrapShouldUnshareNetwork(
    _ processType: WebKit.ProcessLaunchType,
    _ argv0: consuming WTF.String,
    _ isX11: Bool
) -> Bool {
    // gdbserver requires network access for remote debugging.
    let argv0String = argv0.description
    if enableDebugPermissions() && !argv0String.isEmpty && argv0String.hasSuffix("gdbserver") {
        return false
    }

    if remoteInspectorEnabled() {
        return false
    }

    // xdg-dbus-proxy needs access to host abstract sockets to connect to the a11y bus. Secure
    // host services must not use abstract sockets.
    if processType == .DBusProxy {
        return false
    }

    #if WTF_PLATFORM_GTK
    // Also, the web process needs access to host networking if the X server is running over TCP or
    // on a different host's Unix socket; this is likely the case if the first character of DISPLAY
    // is not a colon.
    if processType == .Web && isX11 {
        if let display = getEnv("DISPLAY"), display.utf8.first != 0x3A {
            return false
        }
    }
    #endif

    // Otherwise, only the network process should have network access. If we are the network
    // process, then we are not sandboxed and have already bailed out before this point.
    return true
}

private func bubblewrapDirectoryContainingDBusSocket(_ dbusAddressString: consuming WTF.String) -> WTF.String {
    guard let directory = directoryContainingDBusSocket(dbusAddressString.description) else {
        return WTF.String()
    }
    return WTF.String(fromUTF8: directory)
}

@_expose(Cxx)
@used
func bubblewrapBuildSandboxArgs(
    _ launchOptions: borrowing WebKit.ProcessLaunchOptions,
    _ argv0: consuming WTF.String,
    _ isWayland: Bool,
    _ isX11: Bool,
    _ flatpakInfoFd: Int32,
    _ bwrapInfoFd: Int32,
    _ seccompFd: Int32,
    _ dbusSessionProxyPath: consuming WTF.String,
    _ accessibilityProxyPath: consuming WTF.String
) -> WebKit.LauncherStringVector {
    let processType = launchOptions.processType
    let hostStrings = WebKit.bubblewrapHostStrings()
    let userRuntimeDir = hostStrings[0].description
    let homeDir = hostStrings[1].description
    let userConfigDir = hostStrings[2].description
    let userDataDir = hostStrings[3].description
    let userCacheDir = hostStrings[4].description
    let sandboxedUserRuntimeDir = hostStrings[5].description
    let dataDir = hostStrings[6].description
    let libDir = hostStrings[7].description
    let swiftStdlibPath = hostStrings[8].description
    let pkgLibExecDir = hostStrings[9].description
    let dbusProxyExecutable = hostStrings[10].description
    let currentWorkingDirectory = hostStrings[11].description

    var systemDataDirs: [Swift.String] = []
    if hostStrings.size() > 12 {
        systemDataDirs.reserveCapacity(hostStrings.size() - 12)
        for index in 12..<hostStrings.size() {
            systemDataDirs.append(hostStrings[index].description)
        }
    }

    let dbusSessionProxyPathString = dbusSessionProxyPath.description
    let accessibilityProxyPathString = accessibilityProxyPath.description
    var mediaKeysDirectory = ""
    var waylandSocket = ""
    var accessibilityBusAddress = ""
    var sandboxedAccessibilityBusAddress = ""
    if processType == .Web {
        mediaKeysDirectory = launchOptions.extraInitializationDataValue(WTF.String(fromUTF8: "mediaKeysDirectory")).description
        waylandSocket = launchOptions.extraInitializationDataValue(WTF.String(fromUTF8: "waylandSocket")).description
        #if USE_ATSPI
        accessibilityBusAddress =
            launchOptions.extraInitializationDataValue(
                WTF.String(fromUTF8: "accessibilityBusAddress")
            )
            .description
        sandboxedAccessibilityBusAddress =
            launchOptions.extraInitializationDataValue(
                WTF.String(fromUTF8: "sandboxedAccessibilityBusAddress")
            )
            .description
        #endif
    } else {
        #if USE_ATSPI
        if processType == .DBusProxy {
            accessibilityBusAddress =
                launchOptions.extraInitializationDataValue(
                    WTF.String(fromUTF8: "accessibilityBusAddress")
                )
                .description
        }
        #endif
    }

    var sandboxArgs: [Swift.String] = [
        "--unshare-uts",

        // We assume /etc has safe permissions.
        // At a later point we can start masking privacy-concerning files.
        "--ro-bind", "/etc", "/etc",
        "--dev", "/dev",
        "--proc", "/proc",
        "--tmpfs", "/tmp",
        "--unsetenv", "TMPDIR",
        "--dir", userRuntimeDir,
        "--setenv", "XDG_RUNTIME_DIR", userRuntimeDir,
        "--symlink", "../run", "/var/run",
        "--symlink", "../tmp", "/var/tmp",
        "--ro-bind", "/sys/block", "/sys/block",
        "--ro-bind", "/sys/bus", "/sys/bus",
        "--ro-bind", "/sys/class", "/sys/class",
        "--ro-bind", "/sys/dev", "/sys/dev",
        "--ro-bind", "/sys/devices", "/sys/devices",

        "--ro-bind-try", "/usr/share", "/usr/share",
        "--ro-bind-try", "/usr/local/share", "/usr/local/share",
        "--ro-bind-try", dataDir, dataDir,

        // We only grant access to the libdirs webkit is built with and
        // guess system libdirs. This will always have some edge cases.
        "--ro-bind-try", "/lib", "/lib",
        "--ro-bind-try", "/usr/lib", "/usr/lib",
        "--ro-bind-try", "/usr/local/lib", "/usr/local/lib",
        "--ro-bind-try", libDir, libDir,
    ]

    if !swiftStdlibPath.isEmpty {
        sandboxArgs.append(contentsOf: ["--ro-bind-try", swiftStdlibPath, swiftStdlibPath])
    }

    #if _pointerBitWidth(_64)
    sandboxArgs.append(contentsOf: [
        "--ro-bind-try", "/lib64", "/lib64",
        "--ro-bind-try", "/usr/lib64", "/usr/lib64",
        "--ro-bind-try", "/usr/local/lib64", "/usr/local/lib64",
    ])
    #else
    sandboxArgs.append(contentsOf: [
        "--ro-bind-try", "/lib32", "/lib32",
        "--ro-bind-try", "/usr/lib32", "/usr/lib32",
        "--ro-bind-try", "/usr/local/lib32", "/usr/local/lib32",
    ])
    #endif

    sandboxArgs.append(contentsOf: ["--ro-bind-try", pkgLibExecDir, pkgLibExecDir])

    if enableDebugPermissions() {
        let rrOutputDir = joinPath(userDataDir, "rr")
        sandboxArgs.append(contentsOf: [
            // Other binaries are helpful for debugging such as gdbserver.
            "--ro-bind-try", "/bin", "/bin",
            "--ro-bind-try", "/usr/bin", "/usr/bin",
            // rr writes to this directory.
            "--bind-try", rrOutputDir, rrOutputDir,
        ])
    } else {
        // In some configurations cross pid namespace debugging has issues.
        sandboxArgs.append("--unshare-pid")
    }

    if processType == .DBusProxy {
        sandboxArgs.append(contentsOf: [
            "--ro-bind", dbusProxyExecutable, dbusProxyExecutable,
            "--bind", sandboxedUserRuntimeDir, sandboxedUserRuntimeDir,
        ])

        // xdg-dbus-proxy is trusted, so it's OK to mount the directories that contain the session
        // bus and a11y bus sockets wherever they may be. xdg-dbus-proxy is sandboxed only because
        // we have to mount .flatpak-info in its mount namespace so that portals may use it as a
        // trusted way to get the app ID of the process that is using it.
        if let sessionBusAddress = getEnv("DBUS_SESSION_BUS_ADDRESS"),
            let sessionBusDirectory = directoryContainingDBusSocket(sessionBusAddress, cwd: currentWorkingDirectory)
        {
            sandboxArgs.append(contentsOf: ["--bind", sessionBusDirectory, sessionBusDirectory])
        }

        #if USE_ATSPI
        if let a11yBusDirectory = directoryContainingDBusSocket(accessibilityBusAddress, cwd: currentWorkingDirectory) {
            sandboxArgs.append(contentsOf: ["--bind", a11yBusDirectory, a11yBusDirectory])
        }
        #endif
    }

    if bubblewrapShouldUnshareNetwork(processType, argv0, isX11) {
        sandboxArgs.append("--unshare-net")
    }

    // We would have to parse ld config files for more info.
    _ = bindPathVar(&sandboxArgs, "LD_LIBRARY_PATH")

    if let libraryPath = getEnv("LD_LIBRARY_PATH"), !libraryPath.isEmpty {
        // On distros using a suid bwrap it drops this env var
        // so we have to pass it through to the children.
        sandboxArgs.append(contentsOf: ["--setenv", "LD_LIBRARY_PATH", libraryPath])
    }

    bindSymlinksRealPath(&sandboxArgs, "/etc/resolv.conf")
    bindSymlinksRealPath(&sandboxArgs, "/etc/localtime")

    if flatpakInfoFd != -1 {
        sandboxArgs.append(contentsOf: ["--ro-bind-data", Swift.String(flatpakInfoFd), "/.flatpak-info"])
    }

    bindIfExists(&sandboxArgs, "/run/systemd/journal/socket")
    bindIfExists(&sandboxArgs, "/run/systemd/journal/stdout")

    if bwrapInfoFd != -1 {
        sandboxArgs.append(contentsOf: ["--info-fd", Swift.String(bwrapInfoFd)])
    }

    if processType == .Web {
        #if WTF_PLATFORM_GTK
        #if WTF_PLATFORM_WAYLAND
        if isWayland {
            bindWayland(&sandboxArgs, userRuntimeDir: userRuntimeDir)
            sandboxArgs.append("--unshare-ipc")
        }
        #endif
        #if WTF_PLATFORM_X11
        if isX11 {
            bindX11(&sandboxArgs, homeDir: homeDir)
        }
        #endif
        #endif

        for extraPath in [mediaKeysDirectory, waylandSocket] where !extraPath.isEmpty {
            sandboxArgs.append(contentsOf: ["--bind-try", extraPath, extraPath])
        }

        if !dbusSessionProxyPathString.isEmpty {
            let sandboxedSessionBusPath = joinPath(sandboxedUserRuntimeDir, "bus")
            sandboxArgs.append(contentsOf: [
                "--ro-bind", dbusSessionProxyPathString, sandboxedSessionBusPath,
                "--setenv", "DBUS_SESSION_BUS_ADDRESS", "unix:path=\(sandboxedSessionBusPath)",
            ])
        }

        // FIXME: We should move to Pipewire as soon as viable, Pulse doesn't restrict clients atm.
        bindPulse(&sandboxArgs, userRuntimeDir: userRuntimeDir, userConfigDir: userConfigDir, homeDir: homeDir)
        bindSndio(&sandboxArgs, homeDir: homeDir)
        bindFonts(
            &sandboxArgs,
            userConfigDir: userConfigDir,
            homeDir: homeDir,
            userDataDir: userDataDir,
            userCacheDir: userCacheDir,
            systemDataDirs: systemDataDirs
        )
        bindGStreamerData(&sandboxArgs, userCacheDir: userCacheDir)
        bindOpenGL(&sandboxArgs)

        // Although cameras can be managed via the DesktopPortal, we still need v4l2 for video decoding.
        bindV4l(&sandboxArgs)

        #if USE_ATSPI
        if !accessibilityProxyPathString.isEmpty && !sandboxedAccessibilityBusAddress.isEmpty {
            assert(sandboxedAccessibilityBusAddress.hasPrefix("unix:path="))
            let sandboxedAccessibilityBusPath = Swift.String(sandboxedAccessibilityBusAddress.dropFirst("unix:path=".count))
            sandboxArgs.append(contentsOf: [
                "--ro-bind", accessibilityProxyPathString, sandboxedAccessibilityBusPath,
                "--setenv", "AT_SPI_BUS_ADDRESS", sandboxedAccessibilityBusAddress,
            ])
        }
        #endif
        #if WTF_PLATFORM_GTK
        bindGtkData(&sandboxArgs, userConfigDir: userConfigDir, userDataDir: userDataDir, homeDir: homeDir)
        #endif
    } else {
        // Only X11 users need this for XShm which is only the Web process.
        sandboxArgs.append("--unshare-ipc")
    }

    #if ENABLE_DEVELOPER_MODE
    if let execDirectory = getEnv("WEBKIT_EXEC_PATH") {
        let parentDir = WTF.FileSystemImpl.parentPath(WTF.String(fromUTF8: execDirectory)).description
        bindIfExists(&sandboxArgs, parentDir)
    }

    let executablePath = Swift.String(WTF.FileSystemImpl.currentExecutablePath().toStdString())
    if !executablePath.isEmpty {
        // Our executable is `/foo/bar/bin/Process`, we want `/foo/bar` as a usable prefix
        let firstParent = WTF.FileSystemImpl.parentPath(WTF.String(fromUTF8: executablePath))
        let parentDir = WTF.FileSystemImpl.parentPath(firstParent).description
        bindIfExists(&sandboxArgs, parentDir)
    }
    #endif

    sandboxArgs.append(contentsOf: ["--seccomp", Swift.String(seccompFd)])

    return makeLauncherStringVector(sandboxArgs)
}

#endif
