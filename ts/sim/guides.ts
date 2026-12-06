// Where a configuration's launch guides sit, as GuideClearanceListener.survey finds them: the launch lugs' aft end,
// the guiding station of the best rail button line, and the aft end of the airframe. The kernel turns that into the
// guide-aware rod length and the rail exit probe's offset (kernel/src/sim/flight/listeners.rs,
// effective_rod_length and guide_offset); this side measures the geometry once per stage set.
import { LaunchLug, RailButton } from '../mass/external';
import type { FlightConfiguration } from '../mass/component';
import { MODEL_GUIDED, MODEL_UNGUIDED_BUTTONS } from '../layout.generated';

/** GuideClearanceListener.SAME_LINE_RADIANS (Math.toRadians(1), as java.lang.Math computes it) and SAME_STATION_M. */
const SAME_LINE_RADIANS = 1 * 0.017453292519943295;
const SAME_STATION_M = 0.0005;

/** Two buttons stand on one line when their angles are within a degree, the long way round included. */
function sameLine(a: number, b: number): boolean {
  let d = Math.abs(a - b) % (2 * Math.PI);
  if (d > Math.PI) d = 2 * Math.PI - d;
  return d <= SAME_LINE_RADIANS;
}

/**
 * secondStationFromAft: a line guides until its second-to-last station leaves the rail, so the aft edge of the
 * aftmost button more than half a millimeter forward of the last one; NaN for a line of one station.
 */
function secondStationFromAft(centers: readonly number[], aftEdges: readonly number[]): number {
  let last = Number.NaN;
  for (const c of centers) if (Number.isNaN(last) || c > last) last = c;
  if (Number.isNaN(last)) return Number.NaN;
  let second = Number.NaN;
  let secondAftEdge = Number.NaN;
  centers.forEach((c, i) => {
    if (last - c <= SAME_STATION_M) return;
    if (Number.isNaN(second) || c > second) {
      second = c;
      secondAftEdge = aftEdges[i]!;
    }
  });
  return secondAftEdge;
}

/** railGuideX: the buttons grouped into lines by angle, each line's guiding station, the aftmost of them. */
function railGuideX(angles: readonly number[], centers: readonly number[], aftEdges: readonly number[]): number {
  let best = Number.NaN;
  const taken = angles.map(() => false);
  angles.forEach((angle, i) => {
    if (taken[i]) return;
    const lineCenters: number[] = [];
    const lineAftEdges: number[] = [];
    for (let j = i; j < angles.length; j++) {
      if (taken[j] || !sameLine(angle, angles[j]!)) continue;
      taken[j] = true;
      lineCenters.push(centers[j]!);
      lineAftEdges.push(aftEdges[j]!);
    }
    const x = secondStationFromAft(lineCenters, lineAftEdges);
    if (!Number.isNaN(x) && (Number.isNaN(best) || x > best)) best = x;
  });
  return best;
}

/** overhang: how far the airframe reaches aft of a guide, never less than nothing. */
const overhang = (maxX: number, guideX: number): number => (maxX >= guideX ? maxX - guideX : 0);

/** A configuration's guides: MODEL_GUIDED with the overhang behind its last guide, MODEL_UNGUIDED_BUTTONS, or none. */
export function guideGeometry(config: FlightConfiguration): { flags: number; overhang: number } {
  let lugX = Number.NaN;
  const angles: number[] = [];
  const centers: number[] = [];
  const aftEdges: number[] = [];
  for (const c of config.getActiveComponents()) {
    if (c instanceof LaunchLug) {
      for (const x of c.getComponentLocationsX()) {
        const aft = x + c.getLength();
        if (Number.isNaN(lugX) || aft > lugX) lugX = aft;
      }
    } else if (c instanceof RailButton && c.launchGuide) {
      // A button's origin is its axial center, so its aft edge is half its outer diameter behind.
      const radius = c.getOuterDiameter() / 2.0;
      for (const x of c.getComponentLocationsX()) {
        angles.push(c.getAngleOffset());
        centers.push(x);
        aftEdges.push(x + radius);
      }
    }
  }
  const bound = config.getMaxXAerodynamic();
  const maxX = bound > 0 ? bound : 0;
  const buttonX = railGuideX(angles, centers, aftEdges);
  const lug = Number.isNaN(lugX) ? Number.NaN : overhang(maxX, lugX);
  const button = Number.isNaN(buttonX) ? Number.NaN : overhang(maxX, buttonX);
  // guideOffset: the farther overhang of the two.
  if (!Number.isNaN(lug) && !Number.isNaN(button)) return { flags: MODEL_GUIDED, overhang: Math.max(lug, button) };
  if (!Number.isNaN(lug)) return { flags: MODEL_GUIDED, overhang: lug };
  if (!Number.isNaN(button)) return { flags: MODEL_GUIDED, overhang: button };
  return { flags: angles.length > 0 ? MODEL_UNGUIDED_BUTTONS : 0, overhang: 0 };
}
