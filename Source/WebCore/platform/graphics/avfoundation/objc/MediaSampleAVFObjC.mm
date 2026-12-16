/*
 * Copyright (C) 2016-2021 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#import "config.h"
#import "MediaSampleAVFObjC.h"

#import "CMUtilities.h"
#import "CVUtilities.h"
#import "PixelBuffer.h"
#import "PixelBufferConformerCV.h"
#import "ProcessIdentity.h"
#import "VideoFrameCV.h"
#import <JavaScriptCore/JSCInlines.h>
#import <JavaScriptCore/TypedArrayInlines.h>
#import <wtf/PrintStream.h>
#import <wtf/cf/TypeCastsCF.h>

#import "CoreVideoSoftLink.h"
#import <pal/cf/CoreMediaSoftLink.h>

namespace WebCore {

MediaSampleAVFObjC::MediaSampleAVFObjC(RetainPtr<CMSampleBufferRef>&& sample)
    : m_sample(WTF::move(sample))
{
    commonInit();
}

MediaSampleAVFObjC::MediaSampleAVFObjC(CMSampleBufferRef sample)
    : m_sample(sample)
{
    commonInit();
}

MediaSampleAVFObjC::MediaSampleAVFObjC(CMSampleBufferRef sample, TrackID trackID)
    : m_sample(sample)
    , m_id(trackID)
{
    commonInit();
}

MediaSampleAVFObjC::~MediaSampleAVFObjC() = default;

MediaTime MediaSampleAVFObjC::presentationTime() const
{
    return m_presentationTime;
}

MediaTime MediaSampleAVFObjC::decodeTime() const
{
    return m_decodeTime;
}

MediaTime MediaSampleAVFObjC::duration() const
{
    return m_duration;
}

size_t MediaSampleAVFObjC::sizeInBytes() const
{
    // Per sample overhead was calculated with `leaks` on a process
    // with MallocStackLogging enabled. This value should be occasionally
    // re-validated and updated when OS changes occurr.
    constexpr size_t EstimatedCMSampleBufferOverhead = 1234;

    return PAL::CMSampleBufferGetTotalSampleSize(m_sample.get())
        + sizeof(MediaSampleAVFObjC)
        + EstimatedCMSampleBufferOverhead;
}

PlatformSample MediaSampleAVFObjC::platformSample() const
{
    return PlatformSample { m_sample };
}

MediaSample::SampleFlags MediaSampleAVFObjC::flags() const
{
    int returnValue = sampleBufferFlags(m_sample.get());
#if ENABLE(ENCRYPTED_MEDIA) && HAVE(AVCONTENTKEYSESSION)
    if (!m_keyIDs.isEmpty())
        returnValue |= MediaSample::IsProtected;
#endif

    return SampleFlags(returnValue);
}

}
