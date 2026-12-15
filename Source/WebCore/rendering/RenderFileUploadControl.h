/*
 * Copyright (C) 2006, 2007, 2009, 2012 Apple Inc. All rights reserved.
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
 *
 */

#pragma once

#include "RenderBlockFlow.h"

namespace WebCore {

class HTMLInputElement;

// Each RenderFileUploadControl contains a RenderButton (for opening the file chooser), and
// sufficient space to draw a file icon and filename. The RenderButton has a shadow node
// associated with it to receive click/hover events.

class RenderFileUploadControl final : public RenderBlockFlow {
    WTF_MAKE_TZONE_ALLOCATED(RenderFileUploadControl);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(RenderFileUploadControl);
public:
    RenderFileUploadControl(HTMLInputElement&, UniqueRef<Style::ComputedStyle>&&);
    virtual ~RenderFileUploadControl();

    String buttonValue();
    String fileTextValue() const;

    NODELETE HTMLInputElement& inputElement() const;
    
private:
    void element() const = delete;

    ASCIILiteral renderName() const override { return "RenderFileUploadControl"_s; }

    void updateFromElement() override;
    std::pair<LayoutUnit, LayoutUnit> computeIntrinsicLogicalWidths() const override;
    std::pair<LayoutUnit, LayoutUnit> computeIntrinsicLogicalWidthContributions() override;
    void paintObject(PaintInfo&, const LayoutPoint&) override;
    void paintControl(PaintInfo&, const LayoutPoint&);

    int maxFilenameLogicalWidth() const;

    PositionWithAffinity positionForPoint(const LayoutPoint&, HitTestSource, const RenderFragmentContainer*) override;

    NODELETE HTMLInputElement* uploadButton() const;

    NODELETE static int nodeLogicalWidth(Node*);
#if PLATFORM(COCOA)
    NODELETE static int nodeLogicalHeight(Node*);
#endif

    // FIXME: (rdar://186743273) A static constexpr data member is not imported into Swift, so these are static const.
    static const int afterButtonSpacing = 4;

#if !PLATFORM(COCOA)
    // On Cocoa platforms the icon height matches the button height, to maximize the icon size.
    static const int iconLogicalHeight = 16;
    static const int iconLogicalWidth = 16;
#endif

#if !PLATFORM(IOS_FAMILY)
    static const int iconFilenameSpacing = 2;
#else
    static const int iconFilenameSpacing = afterButtonSpacing;
#endif

    bool m_canReceiveDroppedFiles;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/RenderFileUploadControl.swift");

} // namespace WebCore

SPECIALIZE_TYPE_TRAITS_RENDER_OBJECT(RenderFileUploadControl, isRenderFileUploadControl())
