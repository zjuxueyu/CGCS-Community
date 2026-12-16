#pragma once

#include <QString>

#include "io/LoadProgress.h"
#include "model/GuiModel.h"

namespace gt::io {

// Converts an ANSYS Mechanical APDL command file (command stream, macro, Workbench ds.dat or
// CDWRITE .cdb archive) into a CGCS model. The file is interpreted, not executed: parameters,
// *DO/*IF control flow, macros, *VREAD tables, solid modelling (K/L/A), LMESH/AMESH, selections
// and components are evaluated locally so the generated nodes and elements carry ANSYS numbering.
// SOLVE, UPCOORD and post-processing are never run; values that depend on analysis results are
// reported and skipped instead of being guessed.
class AnsysApdlFileService {
public:
    // On success errorMessage (if given) receives the import log.
    static bool loadGuiModel(const QString& filePath,
                             gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr,
                             const LoadProgressCallback& progressCallback = {});

    // True for .mac/.apdl/.ans/.cdb/.lgw, and for .inp/.dat/.log/.txt files whose content reads
    // as an APDL command stream (legacy CGCS .txt models and Abaqus .inp files do not).
    static bool isApdlFile(const QString& filePath);

    // Content check used by isApdlFile for ambiguous extensions.
    static bool looksLikeApdl(const QString& filePath);
};

} // namespace gt::io
