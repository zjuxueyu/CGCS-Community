#pragma once
#include "io/ProjectFileService.h"

namespace gt::templates {
// Editable CGCS model with one driven time-history task.
gt::io::ProjectWorkspace makeMotorQuadruped();
gt::io::ProjectWorkspace makeIdealQuadruped();
} // namespace gt::templates
