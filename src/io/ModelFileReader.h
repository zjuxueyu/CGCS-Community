#pragma once

#include <QString>

#include "io/LoadProgress.h"
#include "io/ProjectFileService.h"

namespace gt::io {

// Reads any file the Open command accepts into a ProjectWorkspace. Only touches its arguments, so
// the background open runs it on a worker thread.
class ModelFileReader {
public:
    enum class Kind { Project, Txt, Mgt, Iges, Apdl };

    // .cgcs/.gtmodel/.gtjson/.json are projects. APDL command streams are often saved as .txt, so
    // the content decides for ambiguous extensions; forceApdl (the dialog's ANSYS filter) reads
    // every non-project file as APDL.
    static Kind kindOf(const QString& filePath, bool forceApdl);

    // External formats become a new project that holds only the structural model. message gets
    // the failure reason, or on success the conversion log (MGT/IGES/APDL).
    static bool read(const QString& filePath,
                     Kind kind,
                     ProjectWorkspace& workspace,
                     QString* message,
                     const LoadProgressCallback& progressCallback = {});

    // Title of the conversion log shown after the open; empty for .cgcs and TXT (no log).
    static QString importTitle(Kind kind);
};

} // namespace gt::io
