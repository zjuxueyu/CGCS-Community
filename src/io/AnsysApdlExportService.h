#pragma once

#include <QString>

#include "model/GuiModel.h"

namespace gt::io {

// Writes the cables, struts, beams and membranes of a CGCS model as an ANSYS Mechanical APDL
// command stream (SI units): LINK180, BEAM188 (ASEC section, orientation node K) and SHELL181
// membranes (KEYOPT(1)=1), supports, and the nodal loads of every load group behind a factor
// parameter (0 = off, matching the default form-finding without loads).
//
// Prestress is written as data, and an UPCOORD form-finding loop at the end re-applies the
// initial state from it in every pass: Type 1 cables/struts/membranes from their rest length or
// reference metric at the current geometry (INISTATE, CGCS constitutive law), Type 0 elements
// as their fixed force/tension on a small modulus, beam rest lengths as a thermal pre-strain.
// The loop's fixed point is the CGCS equilibrium. Rigid bodies, joints, contact, super elements,
// inflation and temperature loads are not exported; the log lists what was left out.
class AnsysApdlExportService {
public:
    static bool saveGuiModel(const QString& filePath,
                             const gt::model::GuiModel& guiModel,
                             QString* log = nullptr);

    // Same content as saveGuiModel without touching the disk. Returns false (with the reason in
    // log) when the model has nothing to export.
    static bool exportText(const gt::model::GuiModel& guiModel, QString* text, QString* log = nullptr);
};

} // namespace gt::io
