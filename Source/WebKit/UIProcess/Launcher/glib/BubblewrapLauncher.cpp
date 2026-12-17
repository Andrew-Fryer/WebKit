/*
 * Copyright (C) 2018 Igalia S.L.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library. If not, see <http://www.gnu.org/licenses/>.
 */

#include "config.h"
#include "BubblewrapLauncher.h"

#if ENABLE(BUBBLEWRAP_SANDBOX)

#include "WebKit-Swift.h"
#include "XDGDBusProxy.h"
#include <fcntl.h>
#include <glib.h>
#include <seccomp.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <wtf/UniStdExtras.h>
#include <wtf/glib/Application.h>
#include <wtf/glib/GLibExtras.h>
#include <wtf/glib/GRefPtr.h>
#include <wtf/glib/GSpanExtras.h>
#include <wtf/glib/GUniquePtr.h>
#include <wtf/glib/Sandbox.h>
#include <wtf/posix/POSIXExtras.h>

#if PLATFORM(GTK)
#include "Display.h"
#endif

#if !defined(MFD_ALLOW_SEALING) && HAVE(LINUX_MEMFD_H)
#include <linux/memfd.h>
#endif

#include "Syscalls.h"

#if !defined(MFD_ALLOW_SEALING) && HAVE(LINUX_MEMFD_H)

// These defines were added in glibc 2.27, the same release that added memfd_create.
// But the kernel added all of this in Linux 3.17. So it's totally safe for us to
// depend on, as long as we define it all ourselves. Remove this once we depend on
// glibc 2.27.

#define F_ADD_SEALS 1033
#define F_GET_SEALS 1034

#define F_SEAL_SEAL   0x0001
#define F_SEAL_SHRINK 0x0002
#define F_SEAL_GROW   0x0004
#define F_SEAL_WRITE  0x0008

static int memfd_create(const char* name, unsigned flags)
{
    return syscall(__NR_memfd_create, name, flags);
}
#endif // #if !defined(MFD_ALLOW_SEALING) && HAVE(LINUX_MEMFD_H)

#if PLATFORM(GTK)
#define BASE_DIRECTORY "webkitgtk"
#elif PLATFORM(WPE)
#define BASE_DIRECTORY "wpe"
#endif

namespace WebKit {
using namespace WebCore;

LauncherStringVector bubblewrapHostStrings()
{
    GUniquePtr<char> cwd(g_get_current_dir());
    LauncherStringVector result {
        String::fromUTF8(g_get_user_runtime_dir()),
        String::fromUTF8(g_get_home_dir()),
        String::fromUTF8(g_get_user_config_dir()),
        String::fromUTF8(g_get_user_data_dir()),
        String::fromUTF8(g_get_user_cache_dir()),
        String::fromUTF8(sandboxedUserRuntimeDirectory().span()),
        String::fromUTF8(DATADIR),
        String::fromUTF8(LIBDIR),
#if defined(WEBKIT_SWIFT_STDLIB_LIBRARY_PATH)
        String::fromUTF8(WEBKIT_SWIFT_STDLIB_LIBRARY_PATH),
#else
        String(),
#endif
        String::fromUTF8(PKGLIBEXECDIR),
        String::fromUTF8(DBUS_PROXY_EXECUTABLE),
        cwd ? String::fromUTF8(cwd.get()) : String(),
    };
    for (const auto* dataDir : span(g_get_system_data_dirs()))
        result.append(String::fromUTF8(dataDir));
    return result;
}

static int createSealedMemFdWithData(const char* name, std::span<const char8_t> data)
{
    int fd = memfd_create(name, MFD_ALLOW_SEALING);
    if (fd == -1) {
        g_warning("memfd_create failed: %s", g_strerror(errno));
        return -1;
    }

    ssize_t bytesWritten = write(fd, data.data(), data.size());
    if (bytesWritten < 0) {
        g_warning("Writing args to memfd failed: %s", g_strerror(errno));
        close(fd);
        return -1;
    }

    if (static_cast<size_t>(bytesWritten) != data.size()) {
        g_warning("Failed to write all args to memfd");
        close(fd);
        return -1;
    }

    if (lseek(fd, 0, SEEK_SET) == -1) {
        g_warning("lseek failed: %s", g_strerror(errno));
        close(fd);
        return -1;
    }

    if (fcntl(fd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_WRITE | F_SEAL_SEAL) == -1) {
        g_warning("Failed to seal memfd: %s", g_strerror(errno));
        close(fd);
        return -1;
    }

    return fd;
}

int argumentsToFileDescriptor(const Vector<UTF8CString>& args, const char* name)
{
    Vector<char8_t> buffer;
    for (const auto& arg : args)
        buffer.append(arg.spanIncludingNullTerminator());

    int memfd = createSealedMemFdWithData(name, buffer.span());
    if (memfd == -1)
        g_error("Failed to write memfd");

    return memfd;
}

static int createBwrapInfo(GSubprocessLauncher* launcher, const String& instancePath, const String& bwrapInfoPath)
{
    auto instancePathUTF8 = makeUTF8CString(instancePath);
    auto bwrapInfoPathUTF8 = makeUTF8CString(bwrapInfoPath);

    if (g_mkdir_with_parents(instancePathUTF8.legacyCStringPointer(), 0700) == -1) {
        SAFE_G_WARNING("Failed to create '%s': %s", instancePathUTF8, g_strerror(errno));
        return -1;
    }

    int bwrapInfoFD = posixOpen(bwrapInfoPathUTF8, O_CREAT | O_RDWR | O_TRUNC, 0644);
    if (bwrapInfoFD == -1) {
        SAFE_G_WARNING("Failed to create '%s': %s", bwrapInfoPathUTF8, g_strerror(errno));
        return -1;
    }

    g_subprocess_launcher_take_fd(launcher, bwrapInfoFD, bwrapInfoFD);
    return bwrapInfoFD;
}

static UTF8CString seccompErrorMessage(int negativeErrno)
{
    auto message = bubblewrapSeccompStrerror(negativeErrno);
    return message.isNull() ? UTF8CString::unsafeFromUTF8(g_strerror(-negativeErrno)) : makeUTF8CString(message);
}

static int resolveSeccompSyscall(const String& name)
{
    auto nameUTF8 = makeUTF8CString(name);
    int scall = seccomp_syscall_resolve_name(nameUTF8.legacyCStringPointer());
    if (scall != __NR_SCMP_ERROR)
        return scall;

    // Older libseccomp versions may not recognize newer mount/namespace syscalls by name;
    // fall back to the architecture-specific numbers defined in Syscalls.h.
    if (name == "clone3"_s)
        return SCMP_SYS(clone3);
    if (name == "open_tree"_s)
        return SCMP_SYS(open_tree);
    if (name == "move_mount"_s)
        return SCMP_SYS(move_mount);
    if (name == "fsopen"_s)
        return SCMP_SYS(fsopen);
    if (name == "fsconfig"_s)
        return SCMP_SYS(fsconfig);
    if (name == "fsmount"_s)
        return SCMP_SYS(fsmount);
    if (name == "fspick"_s)
        return SCMP_SYS(fspick);
    if (name == "mount_setattr"_s)
        return SCMP_SYS(mount_setattr);

    return __NR_SCMP_ERROR;
}

static int setupSeccomp()
{
#if defined(__s390__) || defined(__s390x__) || defined(__CRIS__)
    struct scmp_arg_cmp cloneArg = SCMP_A1(SCMP_CMP_MASKED_EQ, CLONE_NEWUSER, CLONE_NEWUSER);
#else
    struct scmp_arg_cmp cloneArg = SCMP_A0(SCMP_CMP_MASKED_EQ, CLONE_NEWUSER, CLONE_NEWUSER);
#endif
    struct scmp_arg_cmp tiocstiArg = SCMP_A1(SCMP_CMP_MASKED_EQ, 0xFFFFFFFFu, TIOCSTI);
    struct scmp_arg_cmp tioclinuxArg = SCMP_A1(SCMP_CMP_MASKED_EQ, 0xFFFFFFFFu, TIOCLINUX);

    scmp_filter_ctx seccomp = seccomp_init(SCMP_ACT_ALLOW);
    if (!seccomp)
        g_error("Failed to init seccomp");

    auto rules = bubblewrapSeccompRules();
    for (size_t i = 0; i + 2 < rules.size(); i += 3) {
        int scall = resolveSeccompSyscall(rules[i]);
        if (scall == __NR_SCMP_ERROR) {
            auto name = makeUTF8CString(rules[i]);
            g_info("Unable to block syscall %s: syscall not known to libseccomp?", name.legacyCStringPointer());
            continue;
        }
        int errnum = rules[i + 1] == "ENOSYS"_s ? ENOSYS : EPERM;
        struct scmp_arg_cmp* arg = nullptr;
        if (rules[i + 2] == "clone"_s)
            arg = &cloneArg;
        else if (rules[i + 2] == "tiocsti"_s)
            arg = &tiocstiArg;
        else if (rules[i + 2] == "tioclinux"_s)
            arg = &tioclinuxArg;
        int r = arg ? seccomp_rule_add(seccomp, SCMP_ACT_ERRNO(errnum), scall, 1, *arg) : seccomp_rule_add(seccomp, SCMP_ACT_ERRNO(errnum), scall, 0);
        if (r == -EFAULT)
            g_info("Unable to block syscall %d: syscall not known to libseccomp?", scall);
        else if (r < 0)
            g_error("Failed to block syscall %d: %s", scall, seccompErrorMessage(r).legacyCStringPointer());
    }

    int tmpfd = memfd_create("seccomp-bpf", 0);
    if (tmpfd == -1)
        g_error("Failed to create memfd: %s", g_strerror(errno));

    if (int r = seccomp_export_bpf(seccomp, tmpfd))
        g_error("Failed to export seccomp bpf: %s", seccompErrorMessage(r).legacyCStringPointer());

    if (lseek(tmpfd, 0, SEEK_SET) < 0)
        g_error("lseek failed: %s", g_strerror(errno));

    seccomp_release(seccomp);
    return tmpfd;
}

GRefPtr<GSubprocess> bubblewrapSpawn(GSubprocessLauncher* launcher, const ProcessLauncher::LaunchOptions& launchOptions, XDGDBusProxy& dbusProxy, Vector<const char*>& argv, GError** error)
{
    ASSERT(launcher);

    // For now we are just considering the network process trusted as it
    // requires a lot of access but doesn't execute arbitrary code like
    // the WebProcess where our focus lies.
    if (launchOptions.processType == ProcessLauncher::ProcessType::Network)
        return adoptGRef(g_subprocess_launcher_spawnv(launcher, argv.span().data(), error));

    auto metadata = bubblewrapPrepareSpawnMetadata(getpid(), launchOptions.processIdentifier.toUInt64(), String::fromUTF8(WTF::applicationID().span()), String::fromUTF8(g_get_user_runtime_dir()));
    auto flatpakInfoData = makeUTF8CString(metadata[2]);
    int flatpakInfoFd = createSealedMemFdWithData("flatpak-info", byteCast<char8_t>(flatpakInfoData.span()));
    if (flatpakInfoFd != -1)
        g_subprocess_launcher_take_fd(launcher, flatpakInfoFd, flatpakInfoFd);

    int bwrapInfoFd = createBwrapInfo(launcher, metadata[0], metadata[1]);

    bool isWayland = false;
    bool isX11 = false;
    String dbusSessionProxyPath;
    String accessibilityProxyPath;
    if (launchOptions.processType == ProcessLauncher::ProcessType::Web) {
#if PLATFORM(GTK)
#if PLATFORM(WAYLAND)
        isWayland = Display::singleton().isWayland();
#endif
#if PLATFORM(X11)
        isX11 = Display::singleton().isX11();
#endif
#endif
        if (auto proxyPath = dbusProxy.dbusSessionProxy(BASE_DIRECTORY, flatpakInfoFd != -1 ? XDGDBusProxy::AllowPortals::Yes : XDGDBusProxy::AllowPortals::No))
            dbusSessionProxyPath = String::fromUTF8(proxyPath->span());
#if USE(ATSPI)
        auto accessibilityBusAddress = launchOptions.extraInitializationData.get("accessibilityBusAddress"_s);
        auto sandboxedAccessibilityBusAddress = launchOptions.extraInitializationData.get("sandboxedAccessibilityBusAddress"_s);
        if (!accessibilityBusAddress.isEmpty() && !sandboxedAccessibilityBusAddress.isEmpty()) {
            if (auto a11yPath = dbusProxy.accessibilityProxy(BASE_DIRECTORY, accessibilityBusAddress, launchOptions.extraInitializationData.get<HashTranslatorASCIILiteral>("accessibilityBusName"_s)))
                accessibilityProxyPath = String::fromUTF8(a11yPath->span());
        }
#endif
        dbusProxy.launch(launchOptions);
    }

    int seccompFd = setupSeccomp();
    g_subprocess_launcher_take_fd(launcher, seccompFd, seccompFd);

    auto sandboxArgs = bubblewrapBuildSandboxArgs(launchOptions, (!argv.isEmpty() && argv[0]) ? String::fromLatin1(argv[0]) : String(), isWayland, isX11, flatpakInfoFd, bwrapInfoFd, seccompFd, dbusSessionProxyPath, accessibilityProxyPath).map([](const String& arg) {
        return makeUTF8CString(arg);
    });

    for (const auto& pathAndPermission : launchOptions.extraSandboxPaths) {
        sandboxArgs.append(pathAndPermission.value == SandboxPermission::ReadOnly ? "--ro-bind-try"_s : "--bind-try"_s);
        sandboxArgs.append(pathAndPermission.key);
        sandboxArgs.append(pathAndPermission.key);
    }

    int bwrapFd = argumentsToFileDescriptor(sandboxArgs, "bwrap");
    g_subprocess_launcher_take_fd(launcher, bwrapFd, bwrapFd);

    Vector<UTF8CString> bwrapArgs = {
        ASCIILiteral { BWRAP_EXECUTABLE },
        "--args"_s,
        makeUTF8CString(String::number(bwrapFd)),
        "--"_s,
    };

    Vector<const char*> newArgv(bwrapArgs.size() + argv.size());
    size_t i = 0;

    for (auto& arg : bwrapArgs)
        newArgv[i++] = arg.legacyCStringPointer();
    for (auto& arg : argv)
        newArgv[i++] = arg;

    return adoptGRef(g_subprocess_launcher_spawnv(launcher, newArgv.span().data(), error));
}

};

#endif // ENABLE(BUBBLEWRAP_SANDBOX)
