/*
 * Copyright (C) 2018, 2019, 2026 Apple Inc. All rights reserved.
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
#include "SimulatedInputDispatcher.h"

#include <wtf/text/TextStream.h>

#if ENABLE(WEBDRIVER_ACTIONS_API)

#include "AutomationProtocolObjects.h"
#include "Logging.h"
#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"

namespace WebKit {

// FIXME: Move free-function definitions to Swift when @cxx @implementation supports namespace-level exported functions.
NODELETE VirtualKey normalizedVirtualKey(VirtualKey key)
{
    return swiftNormalizedVirtualKey(key);
}

#if !ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
std::optional<CharKey> pressedCharKey(const String& pressedCharKeyString)
{
    unsigned length = pressedCharKeyString.length();
    if (!length || length > 2)
        return std::nullopt;
    uint32_t charKey = swiftPressedCharKey(length, pressedCharKeyString[0], length == 2 ? pressedCharKeyString[1] : 0);
    return charKey == std::numeric_limits<uint32_t>::max() ? std::nullopt : std::optional<CharKey>(charKey);
}
#endif // !ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)

// FIXME: Move SimulatedInputSourceState and SimulatedInputKeyFrame methods to Swift when @cxx @implementation supports C++ value types.
SimulatedInputSourceState SimulatedInputSourceState::emptyStateForSourceType(SimulatedInputSourceType type)
{
    SimulatedInputSourceState result { };
    auto flags = swiftEmptyStateFlagsForSourceType(type);
    if (flags & 1)
        result.location = WebCore::IntPoint();
    if (flags & 2)
        result.scrollDelta = WebCore::IntSize();
    return result;
}

SimulatedInputKeyFrame::SimulatedInputKeyFrame(Vector<StateEntry>&& entries, IsResetKeyFrame isResetKeyFrame)
    : states(WTF::move(entries))
    , isResetKeyFrame(isResetKeyFrame)
{
}

Seconds SimulatedInputKeyFrame::maximumDuration() const
{
    // The "compute the tick duration" algorithm (§17.4 Dispatching Actions).
    Seconds result;
    for (auto& entry : states)
        result = std::max(result, entry.second.duration.value_or(Seconds(0)));
    
    return result;
}

SimulatedInputKeyFrame SimulatedInputKeyFrame::keyFrameFromStateOfInputSources(const HashMap<String, Ref<SimulatedInputSource>>& inputSources)
{
    auto entries = WTF::map(inputSources.values(), [](auto& inputSource) {
        return StateEntry { inputSource.get(), inputSource->state };
    });
    return SimulatedInputKeyFrame(WTF::move(entries));
}

SimulatedInputKeyFrame SimulatedInputKeyFrame::keyFrameToResetInputSources(const HashMap<String, Ref<SimulatedInputSource>>& inputSources)
{
    auto entries = WTF::map(inputSources.values(), [](auto& inputSource) {
        return StateEntry { inputSource.get(), SimulatedInputSourceState::emptyStateForSourceType(inputSource->type) };
    });
    return SimulatedInputKeyFrame(WTF::move(entries), IsResetKeyFrame::Yes);
}

SimulatedInputDispatcher::SimulatedInputDispatcher(WebPageProxy& page, SimulatedInputDispatcher::Client& client)
    : m_swiftStateID(createSimulatedInputDispatcherState())
    , m_page(page)
    , m_client(client)
    , m_keyFrameTransitionDurationTimer(RunLoop::currentSingleton(), "SimulatedInputDispatcher::KeyFrameTransitionDurationTimer"_s, this, &SimulatedInputDispatcher::keyFrameTransitionDurationTimerFired)
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    , m_pointerMoveInterpolationTimer(RunLoop::currentSingleton(), "SimulatedInputDispatcher::PointerMoveInterpolationTimer"_s, this, &SimulatedInputDispatcher::pointerMoveInterpolationTimerFired)
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    , m_scrollInterpolationTimer(RunLoop::currentSingleton(), "SimulatedInputDispatcher::ScrollInterpolationTimer"_s, this, &SimulatedInputDispatcher::scrollInterpolationTimerFired)
#endif
{
}

SimulatedInputDispatcher::~SimulatedInputDispatcher()
{
    ASSERT(!m_runCompletionHandler);
    ASSERT(!m_keyFrameTransitionDurationTimer.isActive());
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    ASSERT(!m_pointerMoveInterpolationTimer.isActive());
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    ASSERT(!m_scrollInterpolationTimer.isActive());
#endif
    destroySimulatedInputDispatcherState(m_swiftStateID);
}

bool SimulatedInputDispatcher::isActive() const
{
    return !!m_runCompletionHandler;
}

void SimulatedInputDispatcher::invokeRunCompletionHandler(OptionalAutomationCommandError error)
{
    m_registeredInputSources.clear();
    if (auto finish = std::exchange(m_runCompletionHandler, nullptr))
        finish(WTF::move(error));
}

bool SimulatedInputDispatcher::controlTimer(uint8_t kind, double seconds)
{
    RunLoop::Timer* timer = &m_keyFrameTransitionDurationTimer;
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    if (kind == 1)
        timer = &m_pointerMoveInterpolationTimer;
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    if (kind == 2)
        timer = &m_scrollInterpolationTimer;
#endif
    if (seconds >= 0)
        timer->startOneShot(Seconds(seconds));
    else if (seconds == -1)
        timer->stop();
    return timer->isActive();
}

#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
void SimulatedInputDispatcher::clientSimulateMouseInteraction(MouseInteraction interaction, MouseButton button, WebCore::IntPoint location, const String& pointerType, AutomationCompletionHandler&& completionHandler)
{
    m_client.simulateMouseInteraction(protect(m_page), interaction, button, location, pointerType, WTF::move(completionHandler));
}

void SimulatedInputDispatcher::clientClearDoubleClicks()
{
    m_client.clearDoubleClicks();
}
#endif

#if ENABLE(WEBDRIVER_TOUCH_INTERACTIONS)
void SimulatedInputDispatcher::clientSimulateTouchInteraction(TouchInteraction interaction, WebCore::IntPoint location, double durationSeconds, AutomationCompletionHandler&& completionHandler)
{
    m_client.simulateTouchInteraction(protect(m_page), interaction, location, durationSeconds >= 0 ? std::optional<Seconds>(Seconds(durationSeconds)) : std::nullopt, WTF::move(completionHandler));
}
#endif

#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
void SimulatedInputDispatcher::clientSimulateVirtualKeyInteraction(KeyboardInteraction interaction, VirtualKey key, AutomationCompletionHandler&& completionHandler)
{
    m_client.simulateKeyboardInteraction(protect(m_page), interaction, Variant<VirtualKey, CharKey> { key }, WTF::move(completionHandler));
}

void SimulatedInputDispatcher::clientSimulateCharKeyInteraction(KeyboardInteraction interaction, CharKey key, AutomationCompletionHandler&& completionHandler)
{
    m_client.simulateKeyboardInteraction(protect(m_page), interaction, Variant<VirtualKey, CharKey> { key }, WTF::move(completionHandler));
}
#endif

#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
void SimulatedInputDispatcher::clientSimulateWheelInteraction(WebCore::IntPoint location, WebCore::IntSize delta, AutomationCompletionHandler&& completionHandler)
{
    m_client.simulateWheelInteraction(protect(m_page), location, delta, WTF::move(completionHandler));
}
#endif

void SimulatedInputDispatcher::clientViewportInViewCenterPointOfElement(uint64_t frameID, const String& nodeHandle, NodeHandleKind handleKind, SwiftResolvedLocationCompletionHandler&& completionHandler)
{
    auto optionalFrameID = frameID ? std::optional<WebCore::FrameIdentifier>(ObjectIdentifier<WebCore::FrameIdentifierType>(frameID)) : std::nullopt;
    m_client.viewportInViewCenterPointOfElement(protect(m_page), optionalFrameID, nodeHandle, handleKind, [completionHandler = WTF::move(completionHandler)](std::optional<WebCore::IntPoint> location, std::optional<AutomationCommandError> error) mutable {
        completionHandler(SwiftResolvedLocation { location, WTF::move(error) });
    });
}

SimulatedInputSource* SimulatedInputDispatcher::registeredInputSource(uint32_t index) const
{
    return index < m_registeredInputSources.size() ? m_registeredInputSources[index].ptr() : nullptr;
}

static SwiftSimulatedInputSourceState snapshotSourceState(const SimulatedInputSourceState& state)
{
    SwiftSimulatedInputSourceState::CharKeyVector charKeys;
    charKeys.reserveInitialCapacity(state.pressedCharKeys.size());
    for (const auto& charKey : state.pressedCharKeys)
        charKeys.append(charKey);
    SwiftSimulatedInputSourceState::VirtualKeyEntryVector virtualKeys;
    virtualKeys.reserveInitialCapacity(state.pressedVirtualKeys.size());
    for (const auto& entry : state.pressedVirtualKeys)
        virtualKeys.append({ entry.key, entry.value });
    return {
        WTF::move(charKeys),
        WTF::move(virtualKeys),
        state.pressedMouseButton, state.mouseInteraction, state.origin, state.nodeHandle, state.location, state.scrollDelta, state.duration
    };
}

SwiftSimulatedInputSourceState SimulatedInputDispatcher::readInputSourceState(const SimulatedInputSource& source)
{
    return snapshotSourceState(source.state);
}

void SimulatedInputDispatcher::writeInputSourceState(SimulatedInputSource& source, const SwiftSimulatedInputSourceState& state)
{
    SimulatedInputSourceState result { { }, { }, state.pressedMouseButton, state.mouseInteraction, state.origin, state.nodeHandle, state.location, state.scrollDelta, state.duration };
    for (const auto& charKey : state.pressedCharKeys)
        result.pressedCharKeys.add(charKey);
    for (const auto& entry : state.pressedVirtualKeys)
        result.pressedVirtualKeys.add(entry.normalizedKey, entry.rawKey);
    source.state = WTF::move(result);
}

void SimulatedInputDispatcher::setInputSourceLocation(SimulatedInputSource& source, WebCore::IntPoint location)
{
    source.state.location = location;
}

AutomationCommandError SimulatedInputDispatcher::makeAutomationCommandError(Inspector::Protocol::Automation::ErrorMessage type, const String& message)
{
    return message.isNull() ? AutomationCommandError(type) : AutomationCommandError(type, message);
}

// FIXME: (rdar://192229333) Implement run() directly via @cxx @implementation when it can take rvalue references and move-only CompletionHandler&&.
void SimulatedInputDispatcher::run(std::optional<WebCore::FrameIdentifier> frameID, Vector<SimulatedInputKeyFrame>&& keyFrames, const HashMap<String, Ref<SimulatedInputSource>>& inputSources, SimulatedInputRunOptions options, AutomationCompletionHandler&& completionHandler)
{
    ASSERT(!isActive());
    if (isActive()) {
        completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(InternalError));
        return;
    }

    m_runCompletionHandler = WTF::move(completionHandler);
    m_registeredInputSources.clear();
    beginSimulatedInputDispatcherRun(m_swiftStateID, frameID ? frameID->toUInt64() : 0, options);

    auto appendFrame = [&](SimulatedInputKeyFrame& frame) {
        appendSimulatedInputKeyFrame(m_swiftStateID, frame.isResetKeyFrame == SimulatedInputKeyFrame::IsResetKeyFrame::Yes);
        for (auto& entry : frame.states) {
            size_t idx = notFound;
            for (size_t i = 0; i < m_registeredInputSources.size(); ++i) {
                if (m_registeredInputSources[i].ptr() == &entry.first) {
                    idx = i;
                    break;
                }
            }
            if (idx == notFound) {
                idx = m_registeredInputSources.size();
                m_registeredInputSources.append(entry.first);
            }
            appendSimulatedInputKeyFrameEntry(m_swiftStateID, static_cast<uint32_t>(idx), snapshotSourceState(entry.second));
        }
    };

    auto initialKeyFrame = SimulatedInputKeyFrame::keyFrameFromStateOfInputSources(inputSources);
    appendFrame(initialKeyFrame);
    for (auto& keyFrame : keyFrames)
        appendFrame(keyFrame);

    startSimulatedInputDispatcherRun(this);
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_ACTIONS_API)
