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

#pragma once

// FIXME: (rdar://192229397) Every includer of WebCore-Swift.h needs the C++ types its exposed Swift signatures name.

#include <WebCore/PlatformTimeRanges.h>
#include <cstdint>
#include <optional>
#include <wtf/Compiler.h>
#include <wtf/EscapableByteSpan.h>
#include <wtf/Function.h>
#include <wtf/Logger.h>
#include <wtf/MediaTime.h>
#include <wtf/MonotonicTime.h>
#include <wtf/Platform.h>
#include <wtf/Ref.h>
#include <wtf/RefCountable.h>
#include <wtf/RefPtr.h>
#include <wtf/Vector.h>

namespace WebCore {

class AudioTrackPrivate;
class MediaSample;
class SourceBufferPrivate;
class VideoTrackPrivate;

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; these aliases go when it can.
using PlatformTimeRangesVector = Vector<PlatformTimeRanges>;
using MediaSampleRef = Ref<MediaSample>;
using TrackID = uint64_t;
using OptionalTrackID = std::optional<TrackID>;
using OptionalBool = std::optional<bool>;
using OptionalMonotonicTime = std::optional<MonotonicTime>;

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; these go when it can.
using VoidFunctionArgument = WTF::MoveOnlyArgument<Function<void()>>;
using SourceBufferFunctionArgument = WTF::MoveOnlyArgument<Function<void(SourceBufferPrivate&)>>;

// FIXME: (rdar://N) Swift imports every C++ member named end as always unsafe.
inline MediaTime timeRangesEndForSwift(const PlatformTimeRanges& ranges, unsigned index) { return ranges.end(index); }

// FIXME: (rdar://N) Swift does not import MediaTime's operator<=>.
inline bool isMediaTimeLessThan(const MediaTime& a, const MediaTime& b) { return a < b; }

// FIXME: (rdar://N) Swift does not import Logger's log members, which are variadic templates.
bool willLogFromSwift(const Logger&, WTFLogChannel&, WTFLogLevel);
void logFromSwift(const Logger&, WTFLogChannel&, WTFLogLevel, WTF::SpanUInt8 className NOESCAPE, uint64_t identifier, WTF::SpanUInt8 method NOESCAPE);
void logFromSwift(const Logger&, WTFLogChannel&, WTFLogLevel, WTF::SpanUInt8 className NOESCAPE, uint64_t identifier, WTF::SpanUInt8 method NOESCAPE, WTF::SpanUInt8 message NOESCAPE);

#if ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)
class MediaPlayerPrivateMediaSourceAVFObjC;

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
using MediaSourcePlayerTaskArgument = WTF::MoveOnlyArgument<Function<void(MediaPlayerPrivateMediaSourceAVFObjC&)>>;
// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; this alias goes when it can.
using MediaSourcePlayerRefPtr = RefPtr<MediaPlayerPrivateMediaSourceAVFObjC>;
#endif

#if PLATFORM(COCOA)
// FIXME: (rdar://N) Swift passes a foreign reference type to a block as a pointer, so a Function built from a Swift closure cannot take a track by reference; these helpers wrap the closure's block.
Function<void(VideoTrackPrivate&, bool)> videoTrackSelectedChangedCallback(void (^)(VideoTrackPrivate&, bool));
Function<void(AudioTrackPrivate&, bool)> audioTrackEnabledChangedCallback(void (^)(AudioTrackPrivate&, bool));
#endif

} // namespace WebCore
