/*
 * Copyright (C) 2010 Apple Inc. All rights reserved.
 * Portions Copyright (c) 2010 Motorola Mobility, Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY MOTOROLA INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL MOTOROLA INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "ProcessLauncher.h"

#include "BubblewrapLauncher.h"
#include "Connection.h"
#include "FlatpakLauncher.h"
#include "IPCUtilities.h"
#include "ProcessExecutablePath.h"
#include "WebKit-Swift.h"
#include <errno.h>
#include <fcntl.h>
#include <glib.h>
#include <sys/socket.h>
#include <wtf/FileSystem.h>
#include <wtf/RunLoop.h>
#include <wtf/UniStdExtras.h>
#include <wtf/glib/GUniquePtr.h>
#include <wtf/glib/Sandbox.h>
#include <wtf/text/CString.h>
#include <wtf/text/WTFString.h>

#if USE(LIBWPE)
#include "ProcessProviderLibWPE.h"
#endif

#if OS(ANDROID)
#include <wpe/wpe-platform.h>
#endif

#if USE(SYSPROF_CAPTURE)
#include <wtf/unix/UnixFileDescriptor.h>
#endif

namespace WebKit {

String launcherGetEnv(const String& name)
{
    const char* value = g_getenv(makeUTF8CString(name).legacyCStringPointer());
    return value ? String::fromUTF8(value) : String();
}

String ProcessLaunchOptions::extraInitializationDataValue(const String& key) const
{
    return extraInitializationData.get(key);
}

void ProcessLauncher::launchProcess()
{
#if ENABLE(BUBBLEWRAP_SANDBOX)
    RELEASE_ASSERT(m_launchOptions.processType != ProcessLauncher::ProcessType::DBusProxy);
#endif

    bool useLibWPEProvider = false;
#if USE(LIBWPE) && !ENABLE(BUBBLEWRAP_SANDBOX)
    useLibWPEProvider = ProcessProviderLibWPE::singleton().isEnabled();
#endif

    IPC::SocketPair webkitSocketPair = IPC::createPlatformConnection(SOCK_SEQPACKET, processLauncherGLibConnectionOptions(useLibWPEProvider));

#if OS(ANDROID)
    if (auto* processManager = wpe_process_manager_get_default()) {
        WPEProcessType processType;
        switch (m_launchOptions.processType) {
        case ProcessLauncher::ProcessType::Web:
            processType = WPE_PROCESS_TYPE_WEB;
            break;
        case ProcessLauncher::ProcessType::Network:
            processType = WPE_PROCESS_TYPE_NETWORK;
            break;
#if ENABLE(GPU_PROCESS)
        case ProcessLauncher::ProcessType::GPU:
            processType = WPE_PROCESS_TYPE_GPU;
            break;
#endif
        default:
            ASSERT_NOT_REACHED();
            processType = WPE_PROCESS_TYPE_WEB;
            break;
        }

        WPEProcessLaunchOptions* options = wpe_process_launch_options_new(processType,
            static_cast<guint64>(m_launchOptions.processIdentifier.toUInt64()), webkitSocketPair.client.value());
        GUniqueOutPtr<GError> error;
        m_processID = wpe_process_manager_launch(processManager, options, &error.outPtr());
        wpe_process_launch_options_free(options);
        if (!m_processID)
            g_error("Unable to spawn a new child process: %s", error ? error->message : "unknown error");

        // We've finished launching the process, message back to the main run loop.
        RunLoop::mainSingleton().dispatch([protectedThis = protect(*this), this, serverSocket = WTF::move(webkitSocketPair.server)] mutable {
            didFinishLaunchingProcess(m_processID, IPC::Connection::Identifier { WTF::move(serverSocket) });
        });

        return;
    }
#endif
#if USE(LIBWPE) && !ENABLE(BUBBLEWRAP_SANDBOX)
    if (useLibWPEProvider) {
        GUniquePtr<gchar> processIdentifier(g_strdup_printf("%" PRIu64, m_launchOptions.processIdentifier.toUInt64()));
        GUniquePtr<gchar> webkitSocket(g_strdup_printf("%d", webkitSocketPair.client.value()));
        std::array<char*, 3> argv = {
            processIdentifier.get(),
            webkitSocket.get(),
        };

        m_processID = ProcessProviderLibWPE::singleton().launchProcess(m_launchOptions, argv.data(), webkitSocketPair.client.value());
        if (m_processID <= -1)
            g_error("Unable to spawn a new child process");

        // We've finished launching the process, message back to the main run loop.
        RunLoop::mainSingleton().dispatch([protectedThis = protect(*this), this, serverSocket = WTF::move(webkitSocketPair.server)] mutable {
            didFinishLaunchingProcess(m_processID, IPC::Connection::Identifier { WTF::move(serverSocket) });
        });

        return;
    }
#endif

    String executablePath;
    switch (m_launchOptions.processType) {
    case ProcessLauncher::ProcessType::Web:
        executablePath = executablePathOfWebProcess();
        break;
    case ProcessLauncher::ProcessType::Network:
        executablePath = executablePathOfNetworkProcess();
        break;
#if ENABLE(GPU_PROCESS)
    case ProcessLauncher::ProcessType::GPU:
        executablePath = executablePathOfGPUProcess();
        break;
#endif
    default:
        ASSERT_NOT_REACHED();
        return;
    }

    auto realExecutablePath = FileSystem::fileSystemRepresentation(executablePath);
    auto plan = processLauncherGLibBuildLaunchPlan(m_launchOptions, webkitSocketPair.client.value(),
#if ENABLE(DEVELOPER_MODE)
        m_client && m_client->shouldConfigureJSCForTesting()
#else
        false
#endif
    );

    auto utf8Args = plan.args().map([](const String& arg) {
        return makeUTF8CString(arg);
    });
    Vector<const char*> argv;
    argv.reserveInitialCapacity(utf8Args.size() + 2);
    size_t executableIndex = plan.executableArgIndex();
    for (size_t i = 0; i < executableIndex && i < utf8Args.size(); ++i)
        argv.append(utf8Args[i].legacyCStringPointer());
    argv.append(realExecutablePath.legacyCStringPointer());
    for (size_t i = executableIndex; i < utf8Args.size(); ++i)
        argv.append(utf8Args[i].legacyCStringPointer());
    argv.append(nullptr);

    // Warning: we want GIO to be able to spawn with posix_spawn() rather than fork()/exec(), in
    // order to better accommodate applications that use a huge amount of memory or address space
    // in the UI process, like Eclipse. This means we must use GSubprocess in a manner that follows
    // the rules documented in g_spawn_async_with_pipes_and_fds() for choosing between posix_spawn()
    // (optimized/ideal codepath) vs. fork()/exec() (fallback codepath). As of GLib 2.74, the rules
    // relevant to GSubprocess are (a) must inherit fds, (b) must not search path from envp, and (c)
    // must not use a child setup fuction.
    //
    // Please keep this comment in sync with the duplicate comment in XDGDBusProxy::launch.
    GRefPtr<GSubprocessLauncher> launcher = adoptGRef(g_subprocess_launcher_new(G_SUBPROCESS_FLAGS_INHERIT_FDS));
    int webkitClientSocketValue = webkitSocketPair.client.release();
    g_subprocess_launcher_take_fd(launcher.get(), webkitClientSocketValue, webkitClientSocketValue);
#if OS(LINUX)
    Vector<int> flatpakInheritedFDs { webkitClientSocketValue };
#endif

#if USE(SYSPROF_CAPTURE)
    int controlFD = plan.sysprofControlFD();
    UnixFileDescriptor sysprofFd = controlFD != -1 ? UnixFileDescriptor(controlFD, UnixFileDescriptor::Duplicate) : UnixFileDescriptor();
#if OS(LINUX)
    if (sysprofFd)
        flatpakInheritedFDs.append(controlFD);
#endif
    if (sysprofFd) {
        int fd = sysprofFd.release();
        GUniquePtr<char> fdStr(g_strdup_printf("%d", fd));
        g_subprocess_launcher_setenv(launcher.get(), "SYSPROF_CONTROL_FD", fdStr.get(), TRUE);
        g_subprocess_launcher_take_fd(launcher.get(), fd, fd);
    }
#endif

    auto failLaunch = [&] {
        RunLoop::mainSingleton().dispatch([protectedThis = protect(*this), this] {
            didFinishLaunchingProcess(0, { });
        });
    };

    GUniqueOutPtr<GError> error;
    GRefPtr<GSubprocess> process;

#if OS(LINUX)
    auto launchMode = plan.launchMode();
    if (launchMode == ProcessLaunchMode::Flatpak)
        flatpakSpawn(m_launchOptions, argv, flatpakInheritedFDs.span());
#if ENABLE(BUBBLEWRAP_SANDBOX)
    else if (launchMode == ProcessLaunchMode::Bubblewrap)
        process = bubblewrapSpawn(launcher.get(), m_launchOptions, m_dbusProxy, argv, &error.outPtr());
#endif // ENABLE(BUBBLEWRAP_SANDBOX)
    else
#endif // OS(LINUX)
        process = adoptGRef(g_subprocess_launcher_spawnv(launcher.get(), argv.span().data(), &error.outPtr()));

    if (error) {
        g_warning("Unable to spawn a new child process: %s", error->message);
        failLaunch();
        return;
    }

#if OS(LINUX)
    if (plan.shouldMonitorSocket()) {
        GRefPtr<GSocket> socket = adoptGRef(g_socket_new_from_fd(webkitSocketPair.server.release(), &error.outPtr()));
        if (!socket) {
            // Note: g_socket_new_from_fd() takes ownership of the fd only on success, so if this error
            // were not fatal, we would need to close it here.
            g_error("Failed to create pid socket wrapper: %s", error->message);
        }

        // We need to get the pid of the actual WebKit auxiliary process, not the bwrap intermediate
        // process or the pid outside of our Flatpak sandbox. And do it without blocking, because process launching is slow.
        g_socket_set_blocking(socket.get(), FALSE);
        m_socketMonitor.start(socket.get(), G_IO_IN, RunLoop::mainSingleton(), nullptr, [protectedThis = protect(*this), this, socket](GIOCondition) mutable -> gboolean {
            m_socketMonitor.stop();

            // The child, or the sandbox around it, can fail to start after it was spawned.
            GUniqueOutPtr<GError> error;
            m_processID = IPC::Connection::remoteProcessID(socket.get(), &error.outPtr());
            if (!m_processID) {
                g_warning("Child process exited before connecting to the UI process: %s", error->message);
                didFinishLaunchingProcess(0, { });
                return G_SOURCE_REMOVE;
            }

            didFinishLaunchingProcess(m_processID, IPC::Connection::Identifier { { g_socket_get_fd(socket.get()), UnixFileDescriptor::Duplicate } });
            return G_SOURCE_REMOVE;
        });
        return;
    }
#endif

    const char* processIdStr = g_subprocess_get_identifier(process.get());
    if (!processIdStr) {
        g_warning("Spawned process died immediately");
        failLaunch();
        return;
    }

    m_processID = processLauncherGLibParseProcessID(String::fromUTF8(processIdStr));

    RunLoop::mainSingleton().dispatch([protectedThis = protect(*this), this, serverSocket = WTF::move(webkitSocketPair.server)] mutable {
        didFinishLaunchingProcess(m_processID, IPC::Connection::Identifier { WTF::move(serverSocket) });
    });
}

#if OS(ANDROID) || (USE(LIBWPE) && !ENABLE(BUBBLEWRAP_SANDBOX)) || ENABLE(LLVM_PROFILE_GENERATION)
void ProcessLauncher::platformTerminateProcess()
{
#if OS(ANDROID)
    if (auto* processManager = wpe_process_manager_get_default()) {
        wpe_process_manager_terminate(processManager, m_processID);
        return;
    }
#endif

#if USE(LIBWPE) && !ENABLE(BUBBLEWRAP_SANDBOX)
    if (ProcessProviderLibWPE::singleton().isEnabled())
        ProcessProviderLibWPE::singleton().kill(m_processID);
    else
        kill(m_processID, SIGKILL);
#elif ENABLE(LLVM_PROFILE_GENERATION)
    // Ensure auxiliary processes have some time to flush their PGO data.
    kill(m_processID, SIGTERM);
    g_timeout_add(500, [](gpointer data) -> gboolean {
        kill(GPOINTER_TO_INT(data), SIGKILL);
        return G_SOURCE_REMOVE;
    }, GINT_TO_POINTER(m_processID));
#else
    kill(m_processID, SIGKILL);
#endif
}
#endif

} // namespace WebKit
