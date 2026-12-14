/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
 * Copyright (C) 2005, 2006, 2007, 2008, 2009, 2010, 2011 Apple Inc. All rights reserved.
 * Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
 * Copyright (C) 2007, 2008 Eric Seidel <eric@webkit.org>
 * Copyright (C) 2008, 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
 * Copyright (c) 2011, Code Aurora Forum. All rights reserved.
 * Copyright (C) Research In Motion Limited 2011. All rights reserved.
 * Copyright (C) 2012 Google Inc. All rights reserved.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 */

#pragma once

#include "Element.h"
#include <array>
#include <memory>
#include <span>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>

namespace WebCore {

class CSSSelector;

class SWIFT_NONSENDABLE SelectorFilter {
public:
    void pushParent(Element* parent) SWIFT_UNAVAILABLE_IN_SWIFT;
    NODELETE void popParent();
    void parentStackReserveInitialCapacity(size_t initialCapacity) { m_parentStack.reserveInitialCapacity(initialCapacity); }

    using Hashes = std::array<unsigned, 4>;
    bool fastRejectSelector(const Hashes&) const;
    std::span<const uint8_t> filterBytes() const LIFETIME_BOUND SWIFT_UNAVAILABLE_IN_SWIFT
    {
        return m_ancestorIdentifierFilter;
    }

    static void collectElementIdentifierHashes(Element&, Vector<unsigned, 4>&) SWIFT_UNAVAILABLE_IN_SWIFT;

    struct CollectedSelectorHashes {
        using HashVector = Vector<unsigned, 8>;
        HashVector ids;
        HashVector classes;
        HashVector tags;
        HashVector attributes;
    };

    WEBCORE_EXPORT static CollectedSelectorHashes collectHashesForTesting(const CSSSelector&);

private:
    struct ParentStackFrame {
        ParentStackFrame() = default;
        ParentStackFrame(Element* element) : element(element) { }
        const CheckedPtr<Element> element;
        Vector<unsigned, 4> identifierHashes;
    };
    Vector<ParentStackFrame, 20> m_parentStack;

    static constexpr unsigned bloomFilterKeyBits = 12;
    static constexpr size_t bloomFilterTableSize = 1u << bloomFilterKeyBits;
    std::array<uint8_t, bloomFilterTableSize> m_ancestorIdentifierFilter { };
};

} // namespace WebCore
