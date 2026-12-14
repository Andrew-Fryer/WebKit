/*
 * Copyright (C) 2014-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2014 Dhi Aurrahman <diorahman@rockybars.com>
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

#include "CSSSelectorSwiftInterop.h"
#include "HTMLTextFormControlElement.h"
#include "SelectorChecker.h"

namespace WebCore {

ALWAYS_INLINE bool isAutofilled(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 10);
}
ALWAYS_INLINE bool isAutofilledStrongPassword(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 11);
}
ALWAYS_INLINE bool isAutofilledStrongPasswordViewable(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 12);
}
ALWAYS_INLINE bool isAutofilledAndObscured(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 13);
}
ALWAYS_INLINE bool matchesDefaultPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 14);
}
ALWAYS_INLINE bool matchesDisabledPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 15);
}
ALWAYS_INLINE bool matchesEnabledPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 16);
}
ALWAYS_INLINE bool isDefinedElement(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 1);
}
ALWAYS_INLINE bool isMediaDocument(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 17);
}
ALWAYS_INLINE bool isChecked(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 18);
}
ALWAYS_INLINE bool isInRange(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 19);
}
ALWAYS_INLINE bool isOutOfRange(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 20);
}
ALWAYS_INLINE bool isInvalid(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 21);
}
ALWAYS_INLINE bool isOptionalFormControl(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 22);
}
ALWAYS_INLINE bool isRequiredFormControl(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 23);
}
ALWAYS_INLINE bool isValid(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 24);
}
ALWAYS_INLINE bool isWindowInactive(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 25);
}
#if ENABLE(ATTACHMENT_ELEMENT)
ALWAYS_INLINE bool hasAttachment(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 26);
}
#endif
ALWAYS_INLINE bool matchesLangPseudoClass(const Element& element, const FixedVector<PossiblyQuotedIdentifier>& langList)
{
    for (auto& range : langList) {
        if (cssSelectorMatchesLangItem(element, range.identifier, range.wasQuoted))
            return true;
    }
    return false;
}
ALWAYS_INLINE bool matchesReadOnlyPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 27);
}
ALWAYS_INLINE bool matchesReadWritePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 28);
}
ALWAYS_INLINE bool matchesIndeterminatePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 29);
}
#if ENABLE(FULLSCREEN_API)
ALWAYS_INLINE bool matchesFullscreenPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 30);
}
ALWAYS_INLINE bool matchesAnimatingFullscreenTransitionPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 31);
}
ALWAYS_INLINE bool matchesFullscreenDocumentPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 32);
}
ALWAYS_INLINE bool matchesInWindowFullscreenPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 33);
}
#endif
#if ENABLE(PICTURE_IN_PICTURE_API)
ALWAYS_INLINE bool matchesPictureInPicturePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 34);
}
#endif
#if ENABLE(MODEL_ELEMENT_IMMERSIVE)
ALWAYS_INLINE bool matchesImmersivePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 35);
}
#endif
#if ENABLE(VIDEO)
ALWAYS_INLINE bool matchesFutureCuePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 36);
}
ALWAYS_INLINE bool matchesPastCuePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 37);
}
ALWAYS_INLINE bool matchesPlayingPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 38);
}
ALWAYS_INLINE bool matchesPausedPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 39);
}
ALWAYS_INLINE bool matchesSeekingPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 40);
}
ALWAYS_INLINE bool matchesBufferingPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 41);
}
ALWAYS_INLINE bool matchesStalledPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 42);
}
ALWAYS_INLINE bool matchesMutedPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 43);
}
ALWAYS_INLINE bool matchesVolumeLockedPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 44);
}
#endif
ALWAYS_INLINE bool matchesFocusPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 45);
}
ALWAYS_INLINE bool matchesFocusVisiblePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 46);
}
ALWAYS_INLINE bool matchesFocusWithinPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 47);
}
ALWAYS_INLINE bool matchesHtmlDocumentPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 2);
}
ALWAYS_INLINE bool matchesModalPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 48);
}
ALWAYS_INLINE bool matchesPopoverOpenPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 49);
}
ALWAYS_INLINE bool matchesOpenPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 50);
}
ALWAYS_INLINE bool matchesUserInvalidPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 51);
}
ALWAYS_INLINE bool matchesUserValidPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 52);
}
ALWAYS_INLINE bool matchesActiveViewTransitionPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 3);
}
ALWAYS_INLINE bool matchesEvenLessGoodPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 53);
}
ALWAYS_INLINE bool matchesOptimumPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 54);
}
ALWAYS_INLINE bool matchesSuboptimumPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 55);
}
ALWAYS_INLINE bool matchesUsesMenulistPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 56);
}
ALWAYS_INLINE bool matchesSelectPopoverPseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 57);
}
ALWAYS_INLINE bool matchesSelectPreferredSizeOnePseudoClass(const Element& element)
{
    return cssSelectorMatchesTestPredicate(element, 58);
}

} // namespace WebCore
