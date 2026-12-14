/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"

#if !defined(ENABLE_WEBDRIVER_ACTIONS_API) && (ENABLE(WEBDRIVER_MOUSE_INTERACTIONS) || ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS) || ENABLE(WEBDRIVER_TOUCH_INTERACTIONS) || ENABLE(WEBDRIVER_WHEEL_INTERACTIONS))
#define ENABLE_WEBDRIVER_ACTIONS_API 1
#endif

#include "Helpers/Test.h"
#include "InspectorBackendSyncState.h"
#include "InspectorCookieStoreHelpers.h"
#include "WebInspectorUtilities.h"
#include <WebCore/Cookie.h>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string_view>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/JSONValues.h>
#include <wtf/MonotonicTime.h>
#include <wtf/Seconds.h>
#include <wtf/StdLibExtras.h>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

#if ENABLE(WEBDRIVER_BIDI)
#include "APIAutomationSessionClient.h"
#include "WebAutomationSession.h"
#include "WebDriverBidiProcessor.h"
#include <JavaScriptCore/InspectorFrontendChannel.h>
#include <JavaScriptCore/MathCommon.h>
#endif

#if ENABLE(WEBDRIVER_ACTIONS_API)
#include "AutomationProtocolObjects.h"
#include "SimulatedInputDispatcher.h"
#include <WebCore/IntPoint.h>
#include <WebCore/IntSize.h>
#endif

#if (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)
#include "RemoteInspectorClient.h"
#include "RemoteInspectorHTTPServer.h"
#include <gio/gio.h>
#include <libsoup/soup.h>
#include <wtf/glib/GRefPtr.h>
#include <wtf/glib/GSpanExtras.h>
#include <wtf/text/CString.h>
#endif

// In-tree speed and checksum benchmark for the UIProcess Inspector and WebDriver/BiDi
// Automation subsystems. Each TEST runs one deterministic pass by default and checks
// its FNV-1a checksum against the recorded value (0 means unpinned until the first
// baseline run). With WEBKIT_RUN_BENCHMARKS=1, each shape repeats for at least 1.0 s
// and prints:
//     <Shape>: <ms> ms <n> MB/s checksum=<hex>

#if (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)

namespace WebKit {

struct InspectorAutomationBenchSupportAccess {
    static void cancelClientConnection(RemoteInspectorClient& client)
    {
        if (client.m_cancellable)
            g_cancellable_cancel(client.m_cancellable.get());
    }

    static void setBackendCommands(RemoteInspectorClient& client, const char* commands)
    {
        client.setBackendCommands(commands);
    }

    static void setTargets(RemoteInspectorClient& client, uint64_t connectionID, unsigned count, unsigned salt)
    {
        WTF::Vector<RemoteInspectorClient::Target> targets;
        targets.reserveInitialCapacity(count);
        static constexpr std::array<const char*, 3> types { "WebPage", "JavaScript", "ServiceWorker" };
        for (unsigned i = 0; i < count; ++i) {
            auto type = types[(i + salt) % types.size()];
            auto name = makeUTF8CString(makeString("Target "_s, i, " '"_s, salt, '\''));
            auto url = makeUTF8CString(makeString("https://example.org/page/"_s, connectionID, '/', i, "?q="_s, salt));
            targets.append({ static_cast<uint64_t>(i + 1), UTF8CString::unsafeFromUTF8(type), WTF::move(name), WTF::move(url) });
        }
        client.setTargetList(connectionID, WTF::move(targets));
    }

    static void closeClientConnection(RemoteInspectorClient& client)
    {
        client.connectionDidClose();
    }

    static std::unique_ptr<RemoteInspectorHTTPServer> createServer()
    {
        return std::unique_ptr<RemoteInspectorHTTPServer>(new RemoteInspectorHTTPServer());
    }

    static void attachClient(RemoteInspectorHTTPServer& server, std::unique_ptr<RemoteInspectorClient>&& client)
    {
        lazyInitialize(server.m_client, WTF::move(client));
    }

    static unsigned handleRequest(const RemoteInspectorHTTPServer& server, const char* path, SoupMessageHeaders* headers, SoupMessageBody* body)
    {
        return server.handleRequest(path, headers, body);
    }

    static void handleWebSocket(RemoteInspectorHTTPServer& server, const char* path, SoupWebsocketConnection* connection)
    {
        server.handleWebSocket(path, connection);
    }
};

} // namespace WebKit

#endif // (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)

namespace TestWebKitAPI {

namespace InspectorAutomationBench {

// Recorded per-shape FNV-1a checksums on GTK Linux (x86_64 Release).
#if ENABLE(WEBDRIVER_BIDI)
static constexpr uint64_t expectedBidiJsonRpcDispatchChecksum = 0x2e0fc15a326d32beull;
#else
static constexpr uint64_t expectedBidiJsonRpcDispatchChecksum = 0x0000000000000001ull;
#endif
static constexpr uint64_t expectedSimulatedInputActionsChecksum = 0xce3928cac7b4f866ull;
static constexpr uint64_t expectedInspectorCookieAndTargetRoutingChecksum = 0x1080e887f378eccbull;
static constexpr uint64_t expectedRemoteInspectorHTTPAndTargetListChecksum = 0x49053960bb16f418ull;

struct BenchResult {
    uint64_t checksum;
    uint64_t bytes;
};

class Digest {
public:
    void add(uint64_t value)
    {
        m_hash ^= value;
        m_hash *= 0x100000001b3ull;
        m_hash ^= m_hash >> 29;
    }

    void addBytes(std::span<const uint8_t> bytes)
    {
        add(static_cast<uint64_t>(bytes.size()));
        for (; bytes.size() >= 8; bytes = bytes.subspan(8)) {
            uint64_t word = 0;
            memcpySpan(asMutableByteSpan(word), bytes.first(8));
            m_hash ^= word;
            m_hash *= 0x100000001b3ull;
            m_hash ^= m_hash >> 29;
        }
        for (auto byte : bytes) {
            m_hash ^= byte;
            m_hash *= 0x100000001b3ull;
        }
    }

    void addString(const WTF::String& string)
    {
        add(static_cast<uint64_t>(string.length()));
        if (string.isEmpty())
            return;
        if (string.is8Bit()) {
            addBytes(byteCast<uint8_t>(string.span8()));
            return;
        }
        for (auto codeUnit : string.span16())
            add(static_cast<uint64_t>(codeUnit));
    }

    uint64_t value() const { return m_hash; }

private:
    uint64_t m_hash { 0xcbf29ce484222325ull };
};

#if ENABLE(WEBDRIVER_BIDI)

class CapturingFrontendChannel final : public Inspector::FrontendChannel {
public:
    Inspector::FrontendChannel::ConnectionType connectionType() const override
    {
        return Inspector::FrontendChannel::ConnectionType::Local;
    }

    void sendMessageToFrontend(const WTF::String& message) override
    {
        lastMessage = message;
        totalBytes += message.length();
        ++messageCount;
        if (hashMessages)
            digest.addString(message);
    }

    Digest digest;
    WTF::String lastMessage;
    uint64_t totalBytes { 0 };
    unsigned messageCount { 0 };
    bool hashMessages { true };
};

static WTF::String makeDeeplyNestedUnparsableResponse(unsigned depth, int commandID)
{
    WTF::StringBuilder builder;
    builder.append("{\"result\":"_s);
    for (unsigned i = 0; i < depth; ++i)
        builder.append('[');
    builder.append('0');
    for (unsigned i = 0; i < depth; ++i)
        builder.append(']');
    builder.append(",\"id\":"_s, commandID, '}');
    return builder.toString();
}

static BenchResult runBidiJsonRpcDispatch(unsigned iterations)
{
    using WebKit::WebAutomationSession;
    using WebKit::WebDriverBidiProcessor;

    Digest digest;
    uint64_t bytes = 0;

    Ref session = WebAutomationSession::create();
    CapturingFrontendChannel channel;
#if ENABLE(REMOTE_INSPECTOR)
    session->connect(channel, true, false);
#endif

    auto& processor = session->bidiProcessor();

    static constexpr std::array<WTF::ASCIILiteral, 26> errorNames {
        "InternalError"_s,
        "Timeout"_s,
        "JavaScriptError"_s,
        "JavaScriptTimeout"_s,
        "WindowNotFound"_s,
        "FrameNotFound"_s,
        "NodeNotFound"_s,
        "InvalidNodeIdentifier"_s,
        "InvalidElementState"_s,
        "NoJavaScriptDialog"_s,
        "NotImplemented"_s,
        "MissingParameter"_s,
        "InvalidParameter"_s,
        "InvalidSelector"_s,
        "ElementNotInteractable"_s,
        "ElementNotSelectable"_s,
        "ScreenshotError"_s,
        "UnexpectedAlertOpen"_s,
        "TargetOutOfBounds"_s,
        "NoSuchUserContext"_s,
        "NoSuchScript"_s,
        "NoSuchHistoryEntry"_s,
        "NodeIsNotAnElement"_s,
        "NoSuchStoragePartition"_s,
        "UnableToSetCookie"_s,
        "UnknownErrorName"_s,
    };

    static constexpr std::array<int, 6> jsonRpcErrorCodes {
        -32000, -32700, -32600, -32601, -32602, -32603,
    };

    WTF::String deeplyNestedMessage = makeDeeplyNestedUnparsableResponse(450, 4242);

    // Pre-build deterministic JSON objects for helper validation paths.
    WTF::Vector<Ref<JSON::Object>> remoteRefObjects;
    {
        auto sharedOnly = JSON::Object::create();
        sharedOnly->setString("sharedId"_s, "node-shared-001"_s);
        remoteRefObjects.append(WTF::move(sharedOnly));

        auto handleOnly = JSON::Object::create();
        handleOnly->setString("handle"_s, "handle-abc-999"_s);
        remoteRefObjects.append(WTF::move(handleOnly));

        auto both = JSON::Object::create();
        both->setString("sharedId"_s, "node-shared-002"_s);
        both->setString("handle"_s, "handle-def-002"_s);
        remoteRefObjects.append(WTF::move(both));

        auto empty = JSON::Object::create();
        remoteRefObjects.append(WTF::move(empty));

        auto badType = JSON::Object::create();
        badType->setInteger("sharedId"_s, 123);
        remoteRefObjects.append(WTF::move(badType));
    }

    WTF::Vector<Ref<JSON::Object>> serializationOptionObjects;
    {
        auto valid = JSON::Object::create();
        valid->setInteger("maxDomDepth"_s, 4);
        valid->setInteger("maxObjectDepth"_s, 12);
        valid->setString("includeShadowTree"_s, "open"_s);
        serializationOptionObjects.append(WTF::move(valid));

        auto withNulls = JSON::Object::create();
        withNulls->setValue("maxDomDepth"_s, JSON::Value::null());
        withNulls->setValue("maxObjectDepth"_s, JSON::Value::null());
        withNulls->setString("includeShadowTree"_s, "none"_s);
        serializationOptionObjects.append(WTF::move(withNulls));

        auto negativeDepth = JSON::Object::create();
        negativeDepth->setInteger("maxDomDepth"_s, -1);
        serializationOptionObjects.append(WTF::move(negativeDepth));

        auto tooLargeDepth = JSON::Object::create();
        tooLargeDepth->setDouble("maxObjectDepth"_s, static_cast<double>(JSC::maxSafeInteger()) + 2.0);
        serializationOptionObjects.append(WTF::move(tooLargeDepth));

        auto badShadowTree = JSON::Object::create();
        badShadowTree->setString("includeShadowTree"_s, "closed"_s);
        serializationOptionObjects.append(WTF::move(badShadowTree));
    }

    WTF::Vector<Ref<JSON::Value>> integerValues;
    integerValues.append(JSON::Value::create(0));
    integerValues.append(JSON::Value::create(-0.0));
    integerValues.append(JSON::Value::create(static_cast<double>(JSC::maxSafeInteger())));
    integerValues.append(JSON::Value::create(static_cast<double>(JSC::maxSafeInteger()) + 2.0));
    integerValues.append(JSON::Value::create(1.5));
    integerValues.append(JSON::Value::create(WTF::String("42"_s)));
    integerValues.append(JSON::Value::create(true));
    integerValues.append(JSON::Value::null());

    WTF::HashSet<WTF::String> sampleContexts;
    sampleContexts.add("ctx-1"_s);

    for (unsigned i = 0; i < iterations; ++i) {
        switch (i % 10) {
        case 0: {
            WTF::String msg = makeString("{\"id\":"_s, i + 1, ",\"result\":{\"value\":{\"type\":\"number\",\"value\":"_s, i, "}}}"_s);
            bytes += msg.length();
            processor.sendBidiMessage(msg);
            break;
        }
        case 1: {
            WTF::String msg = makeString("{\"method\":\"log.entryAdded\",\"params\":{\"level\":\"info\",\"text\":\"entry-"_s, i, "\"}}"_s);
            bytes += msg.length();
            processor.sendBidiMessage(msg);
            break;
        }
        case 2: {
            auto code = jsonRpcErrorCodes[i % jsonRpcErrorCodes.size()];
            auto name = errorNames[(i / 10) % errorNames.size()];
            WTF::String msg = makeString("{\"id\":"_s, i + 1, ",\"error\":{\"code\":"_s, code, ",\"message\":\""_s, name, ";detail-"_s, i, "\"}}"_s);
            bytes += msg.length();
            processor.sendBidiMessage(msg);
            break;
        }
        case 3: {
            auto name = errorNames[(i / 10) % errorNames.size()];
            WTF::String msg = (i & 1)
                ? makeString("{\"id\":"_s, i + 1, ",\"error\":{\"code\":-32000,\"message\":\""_s, name, ";\"}}"_s)
                : makeString("{\"id\":"_s, i + 1, ",\"error\":{\"code\":-32000,\"message\":\""_s, name, "\"}}"_s);
            bytes += msg.length();
            processor.sendBidiMessage(msg);
            break;
        }
        case 4: {
            bytes += deeplyNestedMessage.length();
            processor.sendBidiMessage(deeplyNestedMessage);
            break;
        }
        case 5: {
            WTF::String msg = (i & 1) ? "[1,2,3]"_s : "not-json-at-all"_s;
            bytes += msg.length();
            processor.sendBidiMessage(msg);
            break;
        }
        case 6: {
            WTF::String cmd = makeString("{\"id\":"_s, i + 1, ",\"method\":\"browser.getUserContexts\",\"params\":{}}"_s);
            bytes += cmd.length();
            processor.processBidiMessage(cmd);
            break;
        }
        case 7: {
            WTF::String cmd = (i & 1)
                ? makeString("{\"id\":"_s, i + 1, ",\"method\":\"unknown.command\",\"params\":{}}"_s)
                : makeString("{\"id\":"_s, i + 1, ",\"method\":\"session.subscribe\",\"params\":{\"events\":[\"invalid.event\"]}}"_s);
            bytes += cmd.length();
            processor.processBidiMessage(cmd);
            break;
        }
        case 8: {
            auto& refObj = remoteRefObjects[i % remoteRefObjects.size()];
            if (auto parsed = WebDriverBidiProcessor::parseRemoteReference(refObj.get())) {
                digest.add(1);
                digest.addString(parsed->sharedId);
                digest.addString(parsed->handle);
            } else
                digest.add(0);

            auto& optObj = serializationOptionObjects[i % serializationOptionObjects.size()];
            auto validated = WebDriverBidiProcessor::validateSerializationOptions(optObj.get());
            digest.add(validated.has_value() ? 1 : 0);
            if (!validated)
                digest.addString(validated.error());

            auto& intVal = integerValues[i % integerValues.size()];
            auto intResult = WebDriverBidiProcessor::integerValue(intVal.get(), 0, static_cast<double>(JSC::maxSafeInteger()));
            digest.add(intResult.has_value() ? static_cast<uint64_t>(*intResult) + 1 : 0);
            bytes += 64;
            break;
        }
        case 9: {
            // Exercise BidiSessionAgent subscribe -> eventIsEnabled -> unsubscribe without hashing random UUIDs.
            channel.hashMessages = false;
            WTF::String subCmd = makeString("{\"id\":"_s, i + 1, ",\"method\":\"session.subscribe\",\"params\":{\"events\":[\"log.entryAdded\",\"browsingContext.load\"]}}"_s);
            bytes += subCmd.length();
            processor.processBidiMessage(subCmd);
            bool logEnabled = processor.eventIsEnabled("log.entryAdded"_s, sampleContexts);
            bool scriptEnabled = processor.eventIsEnabled("script.message"_s, sampleContexts);
            digest.add(logEnabled ? 1 : 0);
            digest.add(scriptEnabled ? 1 : 0);

            WTF::String unsubCmd = makeString("{\"id\":"_s, i + 2, ",\"method\":\"session.unsubscribe\",\"params\":{\"events\":[\"log.entryAdded\",\"browsingContext.load\"]}}"_s);
            bytes += unsubCmd.length();
            processor.processBidiMessage(unsubCmd);
            bool afterUnsub = processor.eventIsEnabled("log.entryAdded"_s, sampleContexts);
            digest.add(afterUnsub ? 1 : 0);
            channel.hashMessages = true;
            break;
        }
        }
    }

    digest.add(channel.digest.value());
    digest.add(channel.messageCount);
    bytes += channel.totalBytes;

#if ENABLE(REMOTE_INSPECTOR)
    session->disconnect(channel);
#endif
    session->setClient(nullptr);

    return { digest.value(), bytes };
}

#endif // ENABLE(WEBDRIVER_BIDI)

#if ENABLE(WEBDRIVER_ACTIONS_API)

static BenchResult runSimulatedInputActions(unsigned iterations)
{
    using WebKit::MouseButton;
    using WebKit::MouseInteraction;
    using WebKit::MouseMoveOrigin;
    using WebKit::SimulatedInputKeyFrame;
    using WebKit::SimulatedInputSource;
    using WebKit::SimulatedInputSourceState;
    using WebKit::SimulatedInputSourceType;
    using WebKit::normalizedVirtualKey;
#if !ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
    using WebKit::pressedCharKey;
#endif

    Digest digest;
    uint64_t bytes = 0;

    using VirtualKey = Inspector::Protocol::Automation::VirtualKey;
    static constexpr std::array<VirtualKey, 30> virtualKeys {
        VirtualKey::Control,
        VirtualKey::ControlRight,
        VirtualKey::Shift,
        VirtualKey::ShiftRight,
        VirtualKey::Alternate,
        VirtualKey::AlternateRight,
        VirtualKey::Meta,
        VirtualKey::MetaRight,
        VirtualKey::Command,
        VirtualKey::CommandRight,
        VirtualKey::DownArrow,
        VirtualKey::DownArrowRight,
        VirtualKey::UpArrow,
        VirtualKey::UpArrowRight,
        VirtualKey::LeftArrow,
        VirtualKey::LeftArrowRight,
        VirtualKey::RightArrow,
        VirtualKey::RightArrowRight,
        VirtualKey::PageUp,
        VirtualKey::PageUpRight,
        VirtualKey::PageDown,
        VirtualKey::PageDownRight,
        VirtualKey::End,
        VirtualKey::EndRight,
        VirtualKey::Home,
        VirtualKey::HomeRight,
        VirtualKey::Delete,
        VirtualKey::DeleteRight,
        VirtualKey::Insert,
        VirtualKey::InsertRight,
    };

#if !ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
    static constexpr std::array<char16_t, 2> astralEmoji { 0xD83D, 0xDE00 };
    static constexpr std::array<char16_t, 1> loneSurrogate { 0xD800 };
    static constexpr std::array<char16_t, 1> bmpChar { 0x4E2D };
    WTF::Vector<WTF::String> charKeyInputs {
        "a"_s,
        "Z"_s,
        ""_s,
        "ab"_s,
        WTF::String(std::span<const char16_t> { astralEmoji }),
        WTF::String(std::span<const char16_t> { loneSurrogate }),
        WTF::String(std::span<const char16_t> { bmpChar }),
    };
#endif

    static constexpr std::array<SimulatedInputSourceType, 6> sourceTypes {
        SimulatedInputSourceType::Null,
        SimulatedInputSourceType::Keyboard,
        SimulatedInputSourceType::Mouse,
        SimulatedInputSourceType::Touch,
        SimulatedInputSourceType::Wheel,
        SimulatedInputSourceType::Pen,
    };

    for (unsigned i = 0; i < iterations; ++i) {
        for (auto key : virtualKeys) {
            auto normalized = normalizedVirtualKey(key);
            digest.add(static_cast<uint64_t>(normalized));
        }
        bytes += virtualKeys.size() * sizeof(VirtualKey);

#if !ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
        for (const auto& input : charKeyInputs) {
            auto parsed = pressedCharKey(input);
            digest.add(parsed.has_value() ? static_cast<uint64_t>(*parsed) + 1 : 0);
            bytes += input.length() * 2 + 4;
        }
#endif

        for (auto type : sourceTypes) {
            auto emptyState = SimulatedInputSourceState::emptyStateForSourceType(type);
            digest.add(emptyState.location.has_value() ? 1 : 0);
            digest.add(emptyState.scrollDelta.has_value() ? 1 : 0);
        }

        WTF::HashMap<WTF::String, Ref<SimulatedInputSource>> inputSources;
        auto keyboard = SimulatedInputSource::create(SimulatedInputSourceType::Keyboard);
        auto mouse = SimulatedInputSource::create(SimulatedInputSourceType::Mouse);
        auto wheel = SimulatedInputSource::create(SimulatedInputSourceType::Wheel);
        auto pauseSource = SimulatedInputSource::create(SimulatedInputSourceType::Null);

        auto rightKey = virtualKeys[(i * 2 + 1) % virtualKeys.size()];
        auto normKey = normalizedVirtualKey(rightKey);
        keyboard->state.pressedVirtualKeys.set(normKey, rightKey);
#if ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
        keyboard->state.pressedCharKeys.add("x"_s);
#else
        keyboard->state.pressedCharKeys.add(static_cast<uint32_t>('a' + (i % 26)));
#endif
        keyboard->state.duration = WTF::Seconds::fromMilliseconds(25 + (i % 50));

        mouse->state.pressedMouseButton = MouseButton::Left;
        mouse->state.mouseInteraction = MouseInteraction::Move;
        mouse->state.origin = MouseMoveOrigin::Viewport;
        mouse->state.location = WebCore::IntPoint(static_cast<int>(i % 800), static_cast<int>((i * 3) % 600));
        mouse->state.duration = WTF::Seconds::fromMilliseconds(100 + (i % 200));

        wheel->state.location = WebCore::IntPoint(100, 150);
        wheel->state.scrollDelta = WebCore::IntSize(static_cast<int>(i % 40) - 20, static_cast<int>((i * 5) % 120) - 60);
        wheel->state.duration = WTF::Seconds::fromMilliseconds(50 + (i % 150));

        pauseSource->state.duration = WTF::Seconds::fromMilliseconds(75);

        inputSources.set("keyboard-1"_s, keyboard.copyRef());
        inputSources.set("mouse-1"_s, mouse.copyRef());
        inputSources.set("wheel-1"_s, wheel.copyRef());
        inputSources.set("null-1"_s, pauseSource.copyRef());

        auto currentFrame = SimulatedInputKeyFrame::keyFrameFromStateOfInputSources(inputSources);
        auto resetFrame = SimulatedInputKeyFrame::keyFrameToResetInputSources(inputSources);

        digest.add(static_cast<uint64_t>(currentFrame.states.size()));
        digest.add(static_cast<uint64_t>(currentFrame.maximumDuration().milliseconds()));
        digest.add(static_cast<uint64_t>(resetFrame.states.size()));
        digest.add(static_cast<uint64_t>(resetFrame.maximumDuration().milliseconds()));
        digest.add(resetFrame.isResetKeyFrame == SimulatedInputKeyFrame::IsResetKeyFrame::Yes ? 1 : 0);

        unsigned resetMouseCount = 0;
        unsigned resetKeyCount = 0;
        for (const auto& entry : resetFrame.states) {
            if (entry.first.type == SimulatedInputSourceType::Mouse && !entry.second.pressedMouseButton)
                ++resetMouseCount;
            if (entry.first.type == SimulatedInputSourceType::Keyboard && entry.second.pressedVirtualKeys.isEmpty() && entry.second.pressedCharKeys.isEmpty())
                ++resetKeyCount;
        }
        digest.add(resetMouseCount);
        digest.add(resetKeyCount);
        bytes += 256;
    }

    return { digest.value(), bytes };
}

#endif // ENABLE(WEBDRIVER_ACTIONS_API)

static BenchResult runInspectorCookieAndTargetRouting(unsigned filterIterations, unsigned stateIterations)
{
    using WebKit::CookieFilter;
    using WebKit::defaultInspectorPageGroupIdentifierForPage;
    using WebKit::inspectorLevelForPage;

    Digest digest;
    uint64_t bytes = 0;

    WTF::Vector<RefPtr<JSON::Object>> filterObjects;
    filterObjects.append(nullptr);
    filterObjects.append(JSON::Object::create());
    {
        auto obj = JSON::Object::create();
        obj->setString("name"_s, "session_id"_s);
        obj->setBoolean("httpOnly"_s, true);
        obj->setBoolean("secure"_s, true);
        filterObjects.append(WTF::move(obj));
    }
    {
        auto obj = JSON::Object::create();
        obj->setString("domain"_s, ".example.org"_s);
        obj->setString("path"_s, "/api"_s);
        obj->setString("partitionKey"_s, ""_s);
        filterObjects.append(WTF::move(obj));
    }
    {
        auto obj = JSON::Object::create();
        obj->setString("name"_s, "prefs"_s);
        obj->setString("value"_s, "dark"_s);
        obj->setString("partitionKey"_s, "https://site.example"_s);
        obj->setBoolean("httpOnly"_s, false);
        filterObjects.append(WTF::move(obj));
    }

    WTF::Vector<WebCore::Cookie> cookies;
    {
        WebCore::Cookie c;
        c.name = "session_id"_s;
        c.value = "abc123"_s;
        c.domain = ".example.org"_s;
        c.path = "/api"_s;
        c.httpOnly = true;
        c.secure = true;
        cookies.append(WTF::move(c));
    }
    {
        WebCore::Cookie c;
        c.name = "session_id"_s;
        c.value = "abc123"_s;
        c.domain = ".example.org"_s;
        c.path = "/api"_s;
        c.httpOnly = true;
        c.secure = false;
        c.partitionKey = ""_s;
        cookies.append(WTF::move(c));
    }
    {
        WebCore::Cookie c;
        c.name = "prefs"_s;
        c.value = "dark"_s;
        c.domain = ".example.org"_s;
        c.path = "/"_s;
        c.httpOnly = false;
        c.secure = true;
        c.partitionKey = "https://site.example"_s;
        cookies.append(WTF::move(c));
    }
    {
        WebCore::Cookie c;
        c.name = "other"_s;
        c.value = "val"_s;
        c.domain = "sub.example.net"_s;
        c.path = "/other"_s;
        c.httpOnly = false;
        c.secure = false;
        c.partitionKey = "https://other.example"_s;
        cookies.append(WTF::move(c));
    }

    for (unsigned i = 0; i < filterIterations; ++i) {
        auto filter = CookieFilter::fromProtocol(filterObjects[i % filterObjects.size()]);
        uint64_t mask = 0;
        for (size_t j = 0; j < cookies.size(); ++j) {
            if (filter.matches(cookies[j]))
                mask |= (1ull << j);
        }
        digest.add(mask);
        bytes += 128;
    }

    Inspector::InspectorBackendSyncState syncState;
    static constexpr std::array<WTF::ASCIILiteral, 4> mediaTypes { "print"_s, "screen"_s, ""_s, "all"_s };
    for (unsigned i = 0; i < stateIterations; ++i) {
        auto media = mediaTypes[i % mediaTypes.size()];
        syncState.setEmulatedMedia(media);
        const auto& overrides = syncState.overrides();
        digest.add(overrides.emulatedMedia.has_value() ? 1 : 0);
        if (overrides.emulatedMedia)
            digest.addString(*overrides.emulatedMedia);
        if (!(i % 7))
            syncState.clear();

        auto level = inspectorLevelForPage(nullptr);
        auto groupID = defaultInspectorPageGroupIdentifierForPage(nullptr);
        digest.add(level);
        digest.addString(groupID);
        bytes += groupID.length() + media.length() + 16;
    }

    return { digest.value(), bytes };
}

#if (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)

class CountingRemoteInspectorObserver final : public WebKit::RemoteInspectorObserver {
public:
    void targetListChanged(WebKit::RemoteInspectorClient&) override
    {
        ++targetListChanges;
    }

    void connectionClosed(WebKit::RemoteInspectorClient&) override
    {
        ++connectionCloses;
    }

    unsigned targetListChanges { 0 };
    unsigned connectionCloses { 0 };
};

static BenchResult runRemoteInspectorHTTPAndTargetList(unsigned httpIterations, unsigned pageIterations)
{
    using WebKit::InspectorAutomationBenchSupportAccess;
    using WebKit::RemoteInspectorClient;
    using WebKit::RemoteInspectorHTTPServer;

    Digest digest;
    uint64_t bytes = 0;

    CountingRemoteInspectorObserver observer;
    auto client = makeUnique<RemoteInspectorClient>("127.0.0.1:0"_s, observer);
    InspectorAutomationBenchSupportAccess::cancelClientConnection(*client);

    static constexpr const char* sampleBackendCommands = "InspectorBackend.registerCommand('Page.enable', [], []);";
    InspectorAutomationBenchSupportAccess::setBackendCommands(*client, sampleBackendCommands);
    digest.addString(client->backendCommandsURL());
    bytes += client->backendCommandsURL().length();

    // Populate a single connectionID so HashMap iteration order is uniquely determined.
    InspectorAutomationBenchSupportAccess::setTargets(*client, 1, 20, 0);

    for (unsigned i = 0; i < pageIterations; ++i) {
        if (i && !(i % 50)) {
            InspectorAutomationBenchSupportAccess::closeClientConnection(*client);
            auto emptyPage = client->buildTargetListPage(RemoteInspectorClient::InspectorType::HTTP).toString();
            digest.addString(emptyPage);
            bytes += emptyPage.length();
            InspectorAutomationBenchSupportAccess::setTargets(*client, 1, 20, i);
        }

        auto httpPage = client->buildTargetListPage(RemoteInspectorClient::InspectorType::HTTP).toString();
        auto uiPage = client->buildTargetListPage(RemoteInspectorClient::InspectorType::UI).toString();
        digest.addString(httpPage);
        digest.addString(uiPage);
        bytes += httpPage.length() + uiPage.length();

        WTF::StringBuilder escapedList;
        client->appendTargetList(escapedList, RemoteInspectorClient::InspectorType::UI, RemoteInspectorClient::ShouldEscapeSingleQuote::Yes);
        auto escapedString = escapedList.toString();
        digest.addString(escapedString);
        bytes += escapedString.length();
    }

    auto server = InspectorAutomationBenchSupportAccess::createServer();
    InspectorAutomationBenchSupportAccess::attachClient(*server, WTF::move(client));

    static constexpr std::array<WTF::ASCIILiteral, 6> invalidWebSocketPaths {
        ""_s,
        "/"_s,
        "/socket"_s,
        "/socket/1"_s,
        "/socket/1/2"_s,
        "/socket/1/2/WebPage/extra"_s,
    };

    for (unsigned i = 0; i < httpIterations; ++i) {
        auto path = invalidWebSocketPaths[i % invalidWebSocketPaths.size()];
        InspectorAutomationBenchSupportAccess::handleWebSocket(*server, path.characters(), nullptr);
        bytes += path.length();

        if (!(i % 10)) {
            SoupMessageHeaders* headers = soup_message_headers_new(SOUP_MESSAGE_HEADERS_RESPONSE);
            SoupMessageBody* body = soup_message_body_new();
            unsigned status = InspectorAutomationBenchSupportAccess::handleRequest(*server, "/", headers, body);
            digest.add(status);
            if (const char* contentType = soup_message_headers_get_one(headers, "Content-Type"))
                digest.addString(WTF::String::fromLatin1(contentType));
            GRefPtr<GBytes> flattened = adoptGRef(soup_message_body_flatten(body));
            auto bodySpan = span(flattened.get());
            if (!bodySpan.empty())
                digest.addBytes(bodySpan);
            bytes += bodySpan.size();
            soup_message_body_unref(body);
            soup_message_headers_unref(headers);
        }

        server->sendMessageToFrontend(1, i + 1, "ping"_s);
        server->targetDidClose(1, i + 1);
    }

    digest.add(observer.targetListChanges);
    digest.add(observer.connectionCloses);

    return { digest.value(), bytes };
}

#endif // (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string_view { value } != "0";
}

template<typename Pass>
static void runShape(WTF::ASCIILiteral name, uint64_t expectedChecksum, Pass&& pass)
{
    BenchResult first = pass();
    if (expectedChecksum)
        EXPECT_EQ(first.checksum, expectedChecksum);
    else {
        EXPECT_NE(first.checksum, 0ull);
        SAFE_PRINTF("%s: checksum=%016llx\n", name, static_cast<unsigned long long>(first.checksum));
        fflush(stdout);
    }

    if (!runsBenchmarks())
        return;

    uint64_t totalBytes = 0;
    auto start = WTF::MonotonicTime::now();
    double elapsed = 0.0;
    do {
        BenchResult result = pass();
        EXPECT_EQ(result.checksum, first.checksum);
        totalBytes += result.bytes;
        elapsed = (WTF::MonotonicTime::now() - start).seconds();
    } while (elapsed < 1.0);

    double megabytesPerSecond = elapsed > 0.0 ? (static_cast<double>(totalBytes) / 1e6 / elapsed) : 0.0;
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed * 1000.0, megabytesPerSecond, static_cast<unsigned long long>(first.checksum));
    fflush(stdout);
}

TEST(InspectorAutomationBench, BidiJsonRpcDispatch)
{
    runShape("BidiJsonRpcDispatch"_s, expectedBidiJsonRpcDispatchChecksum, [] {
#if ENABLE(WEBDRIVER_BIDI)
        return runBidiJsonRpcDispatch(5000);
#else
        return BenchResult { 1, 0 };
#endif
    });
}

TEST(InspectorAutomationBench, SimulatedInputActions)
{
    runShape("SimulatedInputActions"_s, expectedSimulatedInputActionsChecksum, [] {
#if ENABLE(WEBDRIVER_ACTIONS_API)
        return runSimulatedInputActions(2000);
#else
        return BenchResult { 1, 0 };
#endif
    });
}

TEST(InspectorAutomationBench, InspectorCookieAndTargetRouting)
{
    runShape("InspectorCookieAndTargetRouting"_s, expectedInspectorCookieAndTargetRoutingChecksum, [] {
        return runInspectorCookieAndTargetRouting(50000, 2000);
    });
}

TEST(InspectorAutomationBench, RemoteInspectorHTTPAndTargetList)
{
    runShape("RemoteInspectorHTTPAndTargetList"_s, expectedRemoteInspectorHTTPAndTargetListChecksum, [] {
#if (PLATFORM(GTK) || PLATFORM(WPE)) && ENABLE(REMOTE_INSPECTOR)
        return runRemoteInspectorHTTPAndTargetList(5000, 500);
#else
        return BenchResult { 1, 0 };
#endif
    });
}

} // namespace InspectorAutomationBench

} // namespace TestWebKitAPI
