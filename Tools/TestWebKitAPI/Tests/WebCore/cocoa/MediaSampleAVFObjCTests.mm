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

#import "config.h"

#if USE(AVFOUNDATION) && ENABLE(MEDIA_SOURCE)

#import "Helpers/Test.h"
#import <WebCore/MediaSampleAVFObjC.h>
#import <wtf/MediaTime.h>
#import <wtf/RetainPtr.h>

#import <pal/cf/CoreMediaSoftLink.h>

using WebCore::MediaSampleAVFObjC;

namespace TestWebKitAPI {

static RetainPtr<CMSampleBufferRef> createVideoSampleBuffer(CMSampleTimingInfo timing)
{
    CVPixelBufferRef rawPixelBuffer = nullptr;
    if (CVPixelBufferCreate(kCFAllocatorDefault, 16, 16, kCVPixelFormatType_32BGRA, nullptr, &rawPixelBuffer))
        return nullptr;
    RetainPtr pixelBuffer = adoptCF(rawPixelBuffer);

    CMVideoFormatDescriptionRef rawFormatDescription = nullptr;
    if (PAL::CMVideoFormatDescriptionCreateForImageBuffer(kCFAllocatorDefault, pixelBuffer.get(), &rawFormatDescription))
        return nullptr;
    RetainPtr formatDescription = adoptCF(rawFormatDescription);

    CMSampleBufferRef rawSampleBuffer = nullptr;
    if (PAL::CMSampleBufferCreateForImageBuffer(kCFAllocatorDefault, pixelBuffer.get(), true, nullptr, nullptr, formatDescription.get(), &timing, &rawSampleBuffer))
        return nullptr;
    return adoptCF(rawSampleBuffer);
}

// The offset is clamped to the sample's duration as a MediaTime. This offset is later than the one-third-second
// duration, though its CMTime (3333333/10000000 s) is earlier.
TEST(MediaSampleAVFObjC, AdjustedStartTimeClampsOffsetToDurationAsMediaTime)
{
    RetainPtr sampleBuffer = createVideoSampleBuffer({ PAL::CMTimeMake(1, 3), PAL::kCMTimeZero, PAL::kCMTimeZero });
    ASSERT_TRUE(sampleBuffer);
    Ref sample = MediaSampleAVFObjC::create(sampleBuffer.get(), 0);
    ASSERT_EQ(sample->duration(), MediaTime(1, 3));

    auto offset = MediaTime::createWithDouble(0.33333334);
    ASSERT_GT(offset, sample->duration());

    Ref copy = sample->createCopyWithAdjustedStartTime(offset);
    EXPECT_EQ(copy->presentationTime(), MediaTime(1, 3));
    EXPECT_EQ(copy->decodeTime(), MediaTime(1, 3));
    EXPECT_EQ(copy->duration(), MediaTime::zeroTime());
}

// A negative offset is clamped to zero, which leaves the times as they were.
TEST(MediaSampleAVFObjC, AdjustedStartTimeClampsNegativeOffsetToZero)
{
    RetainPtr sampleBuffer = createVideoSampleBuffer({ PAL::CMTimeMake(1, 3), PAL::CMTimeMake(2, 3), PAL::CMTimeMake(2, 3) });
    ASSERT_TRUE(sampleBuffer);
    Ref sample = MediaSampleAVFObjC::create(sampleBuffer.get(), 0);

    Ref copy = sample->createCopyWithAdjustedStartTime(MediaTime(-1, 3));
    EXPECT_EQ(copy->presentationTime(), MediaTime(2, 3));
    EXPECT_EQ(copy->decodeTime(), MediaTime(2, 3));
    EXPECT_EQ(copy->duration(), MediaTime(1, 3));
}

} // namespace TestWebKitAPI

#endif // USE(AVFOUNDATION) && ENABLE(MEDIA_SOURCE)
