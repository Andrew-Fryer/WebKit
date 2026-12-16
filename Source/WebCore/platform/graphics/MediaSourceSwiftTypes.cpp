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
#include "MediaSourceSwiftTypes.h"

#include <wtf/BlockPtr.h>
#include <wtf/LoggerHelper.h>
#include <wtf/text/CString.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

bool willLogFromSwift([[maybe_unused]] const Logger& logger, [[maybe_unused]] WTFLogChannel& channel, [[maybe_unused]] WTFLogLevel level)
{
#if !RELEASE_LOG_DISABLED
    // Logger::willLog's own test, without its call to the observers: the macros in logFromSwift tell them once.
    return (logger.enabled() && (level <= WTFLogLevel::Error || (channel.state != WTFLogChannelState::Off && level <= channel.level))) || Logger::hasMessageHandlerObservers();
#else
    return false;
#endif
}

#if !RELEASE_LOG_DISABLED
static void logLine(const Logger& loggerReference, WTFLogChannel& channelReference, WTFLogLevel level, WTF::SpanUInt8 className, uint64_t identifier, WTF::SpanUInt8 method, std::optional<WTF::SpanUInt8> message)
{
    // The LoggerHelper macros name the object's logger() and logChannel().
    auto logger = [&] -> const Logger& {
        return loggerReference;
    };
    auto logChannel = [&] -> WTFLogChannel& {
        return channelReference;
    };

    CString classNameString { byteCast<char>(className) };
    CString methodName { byteCast<char>(method) };
    Logger::LogSiteIdentifier site { ASCIILiteral::fromLiteralUnsafe(classNameString.data()), methodName.data(), identifier };
    auto log = [&](const auto&... arguments) {
        switch (level) {
        case WTFLogLevel::Always:
            ALWAYS_LOG(site, arguments...);
            break;
        case WTFLogLevel::Error:
            ERROR_LOG(site, arguments...);
            break;
        case WTFLogLevel::Warning:
            WARNING_LOG(site, arguments...);
            break;
        case WTFLogLevel::Info:
            INFO_LOG(site, arguments...);
            break;
        case WTFLogLevel::Debug:
            DEBUG_LOG(site, arguments...);
            break;
        }
    };
    if (!message)
        return log();
    log(String::fromUTF8(*message));
}
#endif

void logFromSwift([[maybe_unused]] const Logger& logger, [[maybe_unused]] WTFLogChannel& channel, [[maybe_unused]] WTFLogLevel level, [[maybe_unused]] WTF::SpanUInt8 className NOESCAPE, [[maybe_unused]] uint64_t identifier, [[maybe_unused]] WTF::SpanUInt8 method NOESCAPE)
{
#if !RELEASE_LOG_DISABLED
    logLine(logger, channel, level, className, identifier, method, std::nullopt);
#endif
}

void logFromSwift([[maybe_unused]] const Logger& logger, [[maybe_unused]] WTFLogChannel& channel, [[maybe_unused]] WTFLogLevel level, [[maybe_unused]] WTF::SpanUInt8 className NOESCAPE, [[maybe_unused]] uint64_t identifier, [[maybe_unused]] WTF::SpanUInt8 method NOESCAPE, [[maybe_unused]] WTF::SpanUInt8 message NOESCAPE)
{
#if !RELEASE_LOG_DISABLED
    logLine(logger, channel, level, className, identifier, method, message);
#endif
}

#if PLATFORM(COCOA)
Function<void(VideoTrackPrivate&, bool)> videoTrackSelectedChangedCallback(void (^block)(VideoTrackPrivate&, bool))
{
    return [block = makeBlockPtr(block)](VideoTrackPrivate& track, bool selected) {
        block(track, selected);
    };
}

Function<void(AudioTrackPrivate&, bool)> audioTrackEnabledChangedCallback(void (^block)(AudioTrackPrivate&, bool))
{
    return [block = makeBlockPtr(block)](AudioTrackPrivate& track, bool enabled) {
        block(track, enabled);
    };
}
#endif

} // namespace WebCore
