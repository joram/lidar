// Minimal involute spur gear and rack, 2D. Extrude them yourself.

function _deg(r) = r * 180 / PI;
function _involute(rb, t) =
    rb * [cos(_deg(t)) + t * sin(_deg(t)), sin(_deg(t)) - t * cos(_deg(t))];
function _rot2(p, a) = [p[0]*cos(a) - p[1]*sin(a), p[0]*sin(a) + p[1]*cos(a)];
function _unit(p) = p / norm(p);

// Spur gear centred on the origin.
module gear2d(teeth, mod = 1.5, pa = 20, backlash = 0.15, steps = 8) {
    rp = mod * teeth / 2;
    rb = rp * cos(pa);
    ra = rp + mod;
    rf = rp - 1.25 * mod;
    tmax = sqrt(pow(ra / rb, 2) - 1);
    inv_pa = tan(pa) - pa * PI / 180;
    half = PI / (2 * teeth) - backlash / (2 * rp);   // half tooth at pitch, rad
    a0 = _deg(half + inv_pa);
    // upper flank, base -> tip
    up = [for (i = [0:steps]) let(p = _involute(rb, tmax * i / steps)) _rot2([p[0], -p[1]], a0)];
    lo = [for (p = up) [p[0], -p[1]]];
    r_in = min(rf, rb) - 1;
    tooth = concat(
        [r_in * _unit(lo[0])],
        lo,
        [for (i = [steps:-1:0]) up[i]],
        [r_in * _unit(up[0])]);
    union() {
        circle(r = rf, $fn = teeth * 4);
        for (i = [0:teeth - 1]) rotate(i * 360 / teeth) polygon(tooth);
    }
}

// One rack tooth centred on x = 0, root at y = 0, pointing +y.
module rack_tooth2d(mod = 1.5, pa = 20, backlash = 0.15) {
    p  = PI * mod;
    hw = p / 4 - backlash / 2;      // half width at pitch line
    hd = 1.25 * mod;                // root to pitch line
    ha = mod;                       // pitch line to tip
    polygon([[-hw - hd * tan(pa), -0.01], [hw + hd * tan(pa), -0.01],
             [hw - ha * tan(pa), hd + ha], [-hw + ha * tan(pa), hd + ha]]);
}

// Rack of n teeth along +x starting at x = 0, root line at y = 0, teeth
// pointing +y. Each tooth is centred at (i + 0.5) * pitch, so racks of whole
// tooth counts butt together with continuous pitch.
module rack2d(n, mod = 1.5, pa = 20, backlash = 0.15)
    for (i = [0:n - 1]) translate([(i + 0.5) * PI * mod, 0]) rack_tooth2d(mod, pa, backlash);
