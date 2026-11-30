# Export every printable part of the gantry to stl/ and check it fits the bed.
#   make            -> all STLs + bed-size check
#   make preview    -> assembly.png
#   make stl/hub.stl

OPENSCAD ?= openscad
BED      ?= 256

PARTS = boom_base boom_cap ceiling_plate orbit_pulley orbit_motor_mount hub axle_spacer pi_tray cw_sleeve cw_box \
        bend_1 bend_2 bend_3 rail_seg base_frame jrail_seg jarc_1 jarc_2 jarc_3 \
        jrail_top_bracket carriage_a carriage_b slider lift_pinion lidar_mount \
        chain_link chain_end_fixed chain_mount_carriage
STL   = $(PARTS:%=stl/%.stl)
SRC   = gantry.scad params.scad chain.scad lib/gears.scad

.PHONY: all stl check preview plates clean

all: check

stl: $(STL)

stl/%.stl: $(SRC)
	@mkdir -p stl
	$(OPENSCAD) -q -o $@ -D 'part="$*"' gantry.scad

check: $(STL)
	python3 check_bounds.py --bed $(BED) $(STL)

preview: $(SRC)
	$(OPENSCAD) -q -o assembly.png --imgsize=1200,1600 --viewall --autocenter \
		--camera=0,0,0,60,0,35,0 --colorscheme=Tomorrow gantry.scad

# four colour-coded print beds (needs numpy + scipy)
plates: $(STL)
	python3 pack_plates.py --grouped --tries 150 --gap 2 --margin 2 --step 5

clean:
	rm -rf stl plates assembly.png
