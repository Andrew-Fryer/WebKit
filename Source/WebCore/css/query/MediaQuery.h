/*
 * Copyright (C) 2022 Apple Inc. All rights reserved.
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
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <WebCore/GenericMediaQueryTypes.h>
#include <wtf/Box.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/SwiftBridging.h>

namespace WebCore::MQ {

enum class Prefix : uint8_t { Not, Only };

struct SWIFT_NONSENDABLE MediaQuery {
    Markable<Prefix> prefix;
    uint8_t dynamicDependencies { 0 };
    AtomString mediaType;
    Markable<Condition, ConditionMarkableTraits> condition SWIFT_UNAVAILABLE_IN_SWIFT { };
};

using MediaQueryList
    SWIFT_UNAVAILABLE_IN_SWIFT = Vector<MediaQuery>;

// Use Box<const MediaQueryList> to share immutable lists with multiple owners,
// copying by handle and treating a null Box as an empty list to reduce allocations.
inline Box<const MediaQueryList> makeShared(MediaQueryList&& list) SWIFT_UNAVAILABLE_IN_SWIFT
{
    if (list.isEmpty())
        return { };
    return Box<const MediaQueryList>::create(WTF::move(list));
}

inline const MediaQueryList& sourceOrEmpty(const Box<const MediaQueryList>& list) SWIFT_UNAVAILABLE_IN_SWIFT
{
    static NeverDestroyed<const MediaQueryList> emptyList;
    return list ? *list : emptyList.get();
}

struct SWIFT_NONSENDABLE SWIFT_UNAVAILABLE_IN_SWIFT MediaQueryResult {
    SWIFT_UNSAFE MediaQueryList mediaQueryList;
    bool result;
};

}
