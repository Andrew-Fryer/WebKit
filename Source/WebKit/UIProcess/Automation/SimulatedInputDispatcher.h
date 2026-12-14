/*
 * Copyright (C) 2018, 2019 Apple Inc. All rights reserved.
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

#pragma once

#include "AutomationProtocolObjects.h"
#include <wtf/CompletionHandler.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

class AutomationCommandError {
public:
    Inspector::Protocol::Automation::ErrorMessage type;
    std::optional<String> message { std::nullopt };

    AutomationCommandError(Inspector::Protocol::Automation::ErrorMessage type)
        : type(type) { }

    AutomationCommandError(Inspector::Protocol::Automation::ErrorMessage type, const String& message)
        : type(type)
        , message(message) { }

    String toProtocolString();
};

using AutomationCompletionHandler = WTF::CompletionHandler<void(std::optional<AutomationCommandError>)>;

} // namespace WebKit

#if !defined(ENABLE_WEBDRIVER_ACTIONS_API) && (ENABLE(WEBDRIVER_MOUSE_INTERACTIONS) || ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS) || ENABLE(WEBDRIVER_TOUCH_INTERACTIONS) || ENABLE(WEBDRIVER_WHEEL_INTERACTIONS))
#define ENABLE_WEBDRIVER_ACTIONS_API 1
#endif

#if ENABLE(WEBDRIVER_ACTIONS_API)

#include <WebCore/FloatPoint.h>
#include <WebCore/FloatSize.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/IntPoint.h>
#include <WebKit/WKDeclarationSpecifiers.h>
#include <wtf/ListHashSet.h>
#include <wtf/RefCountedAndCanMakeWeakPtr.h>
#include <wtf/RunLoop.h>
#include <wtf/Seconds.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>

namespace WebKit {

enum class NodeHandleKind : bool;
using OptionalAutomationCommandError = std::optional<AutomationCommandError>;

class WebPageProxy;

using KeyboardInteraction = Inspector::Protocol::Automation::KeyboardInteractionType;
using VirtualKey = Inspector::Protocol::Automation::VirtualKey;
using VirtualKeyMap = HashMap<VirtualKey, VirtualKey, WTF::IntHash<VirtualKey>>;

// https://w3c.github.io/webdriver/#dfn-normalised-key-value
NODELETE WK_EXPORT VirtualKey normalizedVirtualKey(VirtualKey);

#if ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
// A CharKey must only ever represent a single unicode codepoint or a single grapheme cluster.
using CharKey = String;
using CharKeySet = ListHashSet<String>;
#else
using CharKey = char32_t;
using CharKeySet = ListHashSet<uint32_t>;

WK_EXPORT std::optional<CharKey> pressedCharKey(const String&);
#endif
using MouseButton = Inspector::Protocol::Automation::MouseButton;
using MouseInteraction = Inspector::Protocol::Automation::MouseInteraction;
using MouseMoveOrigin = Inspector::Protocol::Automation::MouseMoveOrigin;
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
using KeyboardInteractionSpec = std::pair<KeyboardInteraction, Variant<VirtualKey, CharKey>>;
#endif

enum class SimulatedInputSourceType {
    Null, // Used to induce a minimum duration.
    Keyboard,
    Mouse,
    Touch,
    Wheel,
    Pen,
};

enum class TouchInteraction {
    TouchDown,
    MoveTo,
    LiftUp,
};

struct SimulatedInputSourceState {
    CharKeySet pressedCharKeys;
    VirtualKeyMap pressedVirtualKeys;
    std::optional<MouseButton> pressedMouseButton;
    std::optional<MouseInteraction> mouseInteraction;
    std::optional<MouseMoveOrigin> origin;
    std::optional<String> nodeHandle;
    std::optional<WebCore::IntPoint> location;
    std::optional<WebCore::IntSize> scrollDelta;
    std::optional<Seconds> duration;

    WK_EXPORT static SimulatedInputSourceState emptyStateForSourceType(SimulatedInputSourceType);
};

struct SimulatedInputSource : public RefCounted<SimulatedInputSource> {
public:
    SimulatedInputSourceType type;

    // The last state associated with this input source.
    SimulatedInputSourceState state;

    static Ref<SimulatedInputSource> create(SimulatedInputSourceType type)
    {
        return adoptRef(*new SimulatedInputSource(type));
    }

private:
    SimulatedInputSource(SimulatedInputSourceType type)
        : type(type)
        , state(SimulatedInputSourceState::emptyStateForSourceType(type))
    { }
};

struct SimulatedInputKeyFrame {
public:
    using StateEntry = std::pair<SimulatedInputSource&, SimulatedInputSourceState>;

    // The keyframe that resets every input source (§17.6 Release Actions) may change several keys at
    // once; a keyframe from a tick changes at most one per input source.
    enum class IsResetKeyFrame : bool { No, Yes };

    explicit SimulatedInputKeyFrame(Vector<StateEntry>&&, IsResetKeyFrame = IsResetKeyFrame::No);
    WK_EXPORT Seconds maximumDuration() const;

    WK_EXPORT static SimulatedInputKeyFrame keyFrameFromStateOfInputSources(const HashMap<String, Ref<SimulatedInputSource>>&);
    WK_EXPORT static SimulatedInputKeyFrame keyFrameToResetInputSources(const HashMap<String, Ref<SimulatedInputSource>>&);

    Vector<StateEntry> states;
    IsResetKeyFrame isResetKeyFrame { IsResetKeyFrame::No };
};

struct SimulatedInputViewport {
    WebCore::FloatPoint originInMainFrameViewport;
    WebCore::FloatSize size;
};

struct SimulatedInputRunOptions {
    std::optional<SimulatedInputViewport> viewport;
    bool interpolatePointerMoves { false };
    NodeHandleKind elementOriginHandleKind { };
    // FIXME: Classic sends each scroll's own delta too, so it shouldn't diff consecutive states either. <https://webkit.org/b/332993>
    bool scrollDeltasArePerAction { false };
    // FIXME: Classic should spread a scroll over its duration too. <https://webkit.org/b/333196>
    bool interpolateScrolls { false };
};

struct SwiftSimulatedInputVirtualKeyEntry {
    VirtualKey normalizedKey;
    VirtualKey rawKey;
};

struct SwiftSimulatedInputSourceState {
    using CharKeyVector = Vector<CharKey>;
    using VirtualKeyEntryVector = Vector<SwiftSimulatedInputVirtualKeyEntry>;

    CharKeyVector pressedCharKeys;
    VirtualKeyEntryVector pressedVirtualKeys;
    std::optional<MouseButton> pressedMouseButton;
    std::optional<MouseInteraction> mouseInteraction;
    std::optional<MouseMoveOrigin> origin;
    std::optional<String> nodeHandle;
    std::optional<WebCore::IntPoint> location;
    std::optional<WebCore::IntSize> scrollDelta;
    std::optional<Seconds> duration;
};

struct SwiftResolvedLocation {
    std::optional<WebCore::IntPoint> location;
    std::optional<AutomationCommandError> error;
};

using SwiftResolvedLocationCompletionHandler = WTF::CompletionHandler<void(SwiftResolvedLocation)>;

class SimulatedInputDispatcher : public RefCountedAndCanMakeWeakPtr<SimulatedInputDispatcher> {
    WTF_MAKE_NONCOPYABLE(SimulatedInputDispatcher);
public:
    class Client {
    public:
        virtual ~Client() { }
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
        virtual void simulateMouseInteraction(WebPageProxy&, MouseInteraction, MouseButton, const WebCore::IntPoint& locationInView, const String& pointerType, AutomationCompletionHandler&&) = 0;
        virtual void clearDoubleClicks() = 0;
#endif
#if ENABLE(WEBDRIVER_TOUCH_INTERACTIONS)
        virtual void simulateTouchInteraction(WebPageProxy&, TouchInteraction, const WebCore::IntPoint& locationInView, std::optional<Seconds> duration, AutomationCompletionHandler&&) = 0;
#endif
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
        virtual void simulateKeyboardInteraction(WebPageProxy&, KeyboardInteraction, Variant<VirtualKey, CharKey>&&, AutomationCompletionHandler&&) = 0;
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
        virtual void simulateWheelInteraction(WebPageProxy&, const WebCore::IntPoint& locationInView, const WebCore::IntSize& delta, AutomationCompletionHandler&&) = 0;
#endif
        virtual void viewportInViewCenterPointOfElement(WebPageProxy&, std::optional<WebCore::FrameIdentifier>, const String& nodeHandle, NodeHandleKind, Function<void (std::optional<WebCore::IntPoint>, std::optional<AutomationCommandError>)>&&) = 0;
    };

    static Ref<SimulatedInputDispatcher> create(WebPageProxy& page, SimulatedInputDispatcher::Client& client)
    {
        return adoptRef(*new SimulatedInputDispatcher(page, client));
    }

    ~SimulatedInputDispatcher();

    void run(std::optional<WebCore::FrameIdentifier>, Vector<SimulatedInputKeyFrame>&& keyFrames, const HashMap<String, Ref<SimulatedInputSource>>& inputSources, SimulatedInputRunOptions, AutomationCompletionHandler&&);
    void cancel(AutomationCommandError);

    NODELETE bool isActive() const;

    void keyFrameTransitionDurationTimerFired();
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    void pointerMoveInterpolationTimerFired();
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    void scrollInterpolationTimerFired();
#endif

    // Thin C++ runtime/client adapters called by SimulatedInputDispatcher.swift.
    void invokeRunCompletionHandler(OptionalAutomationCommandError);
    bool controlTimer(uint8_t kind, double seconds);

#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    void clientSimulateMouseInteraction(MouseInteraction, MouseButton, WebCore::IntPoint, const String& pointerType, AutomationCompletionHandler&&);
    void clientClearDoubleClicks();
#endif
#if ENABLE(WEBDRIVER_TOUCH_INTERACTIONS)
    void clientSimulateTouchInteraction(TouchInteraction, WebCore::IntPoint, double durationSeconds, AutomationCompletionHandler&&);
#endif
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
    void clientSimulateVirtualKeyInteraction(KeyboardInteraction, VirtualKey, AutomationCompletionHandler&&);
    void clientSimulateCharKeyInteraction(KeyboardInteraction, CharKey, AutomationCompletionHandler&&);
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    void clientSimulateWheelInteraction(WebCore::IntPoint, WebCore::IntSize, AutomationCompletionHandler&&);
#endif
    void clientViewportInViewCenterPointOfElement(uint64_t frameID, const String& nodeHandle, NodeHandleKind, SwiftResolvedLocationCompletionHandler&&);
    SimulatedInputSource* registeredInputSource(uint32_t index) const;
    static SwiftSimulatedInputSourceState readInputSourceState(const SimulatedInputSource&);
    static void writeInputSourceState(SimulatedInputSource&, const SwiftSimulatedInputSourceState&);
    static void setInputSourceLocation(SimulatedInputSource&, WebCore::IntPoint);
    static AutomationCommandError makeAutomationCommandError(Inspector::Protocol::Automation::ErrorMessage, const String& message);

    uint64_t m_swiftStateID { 0 };

private:
    SimulatedInputDispatcher(WebPageProxy&, SimulatedInputDispatcher::Client&);

    WeakRef<WebPageProxy> m_page;
    SimulatedInputDispatcher::Client& m_client;
    AutomationCompletionHandler m_runCompletionHandler;
    RunLoop::Timer m_keyFrameTransitionDurationTimer;
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    RunLoop::Timer m_pointerMoveInterpolationTimer;
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    RunLoop::Timer m_scrollInterpolationTimer;
#endif
    Vector<Ref<SimulatedInputSource>> m_registeredInputSources;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_ACTIONS_API)
