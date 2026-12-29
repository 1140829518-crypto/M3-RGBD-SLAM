#pragma once

// Read-only optimizer boundary observation for the isolated MASK/BBOX test.
// This value never feeds optimizer control, weights, residuals or pose updates.
namespace M3RegionAudit {
extern thread_local int originalGraphEdges;
}
