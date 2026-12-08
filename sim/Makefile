PY ?= python3
MOD ?= 1
MODEL_DIR ?= nn/models/bidirectional_waterfall
export SYS_CC := $(abspath tools/vl_compile.sh)
export SYS_RUN := $(abspath tools/vl_run.sh)
.PHONY: link neural
link:
	mkdir -p vectors
	PY="$(PY)" MOD="$(MOD)" bash run_link.sh
neural:
	mkdir -p vectors
	PY="$(PY)" MOD="$(MOD)" BNN_IMAGE="$(MODEL_DIR)/joint_plane.kbd" DECODER_MODEL="$(MODEL_DIR)/mod$(MOD).json" bash run_link.sh

.PHONY: decoder
decoder:
	$(PY) tools/replay_neural_llr.py build/decoder

.PHONY: bootstrap_header tdd_profile
VERILOG := $(wildcard ../rtl/*/*.v)
bootstrap_header:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -o build/tb_bootstrap.vvp $(VERILOG) tb/tb_bootstrap.v
	cd .. && $(SYS_RUN) -N sim/build/tb_bootstrap.vvp > sim/build/tb_bootstrap.log
	grep '^PASS' build/tb_bootstrap.log

tdd_profile:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -DTDD_PFX='"sim/build/tdd_profile"' -P tb_tdd.EN2=0 -P tb_tdd.FRAME_PROFILE=1 -P tb_tdd.RUN_US=60000 -o build/tb_tdd_profile.vvp $(VERILOG) tb/tb_tdd.v
	cd .. && $(SYS_RUN) -N sim/build/tb_tdd_profile.vvp > sim/build/tb_tdd_profile.log
	grep '^PASS' build/tb_tdd_profile.log
	cd .. && $(PY) sim/golden/tdd_check.py --prefix sim/build/tdd_profile --en 1,1,0

.PHONY: live_profile
live_profile:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -o build/tb_live_profile.vvp $(VERILOG) tb/tb_live_profile.v
	cd .. && $(SYS_RUN) -N sim/build/tb_live_profile.vvp > sim/build/tb_live_profile.log
	grep '^PASS' build/tb_live_profile.log

.PHONY: slot_guard tdd_live_air
slot_guard:
	mkdir -p build
	$(SYS_CC) -o build/tb_slot_guard.vvp ../rtl/modem/kbnn_tdd_ctl.v tb/tb_mask_guard.v
	$(SYS_RUN) -N build/tb_slot_guard.vvp > build/tb_slot_guard.log
	grep '^PASS' build/tb_slot_guard.log

tdd_live_air:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -DTDD_PFX='"sim/build/tdd_live_air"' -P tb_tdd.EN2=0 -P tb_tdd.FRAME_PROFILE=1 -P tb_tdd.DMOD=0 -P tb_tdd.LIVE_SWITCH=1 -P tb_tdd.SYNC_MARGIN=49 -P tb_tdd.RUN_US=170000 -o build/tb_tdd_live_air.vvp $(VERILOG) tb/tb_tdd.v
	cd .. && $(SYS_RUN) -N sim/build/tb_tdd_live_air.vvp > sim/build/tb_tdd_live_air.log
	grep '^PASS' build/tb_tdd_live_air.log
	cd .. && for stage in initial restored; do $(PY) sim/golden/tdd_check.py --prefix sim/build/tdd_live_air --en 1,1,0 --stage $$stage --min 8 || exit 1; done

.PHONY: tdd_live_roles
tdd_live_roles:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -DTDD_PFX='"sim/build/tdd_live_roles"' -P tb_tdd.EN2=0 -P tb_tdd.FRAME_PROFILE=1 -P tb_tdd.DMOD=0 -P tb_tdd.LIVE_ROLES=1 -P tb_tdd.SYNC_MARGIN=49 -P tb_tdd.RUN_US=170000 -o build/tb_tdd_live_roles.vvp $(VERILOG) tb/tb_tdd.v
	cd .. && $(SYS_RUN) -N sim/build/tb_tdd_live_roles.vvp > sim/build/tb_tdd_live_roles.log
	grep '^PASS' build/tb_tdd_live_roles.log
	cd .. && $(PY) sim/golden/tdd_check.py --prefix sim/build/tdd_live_roles --en 1,1,0 --stage initial --nr 0 --min 8
	cd .. && $(PY) sim/golden/tdd_check.py --prefix sim/build/tdd_live_roles --en 1,1,0 --stage restored --nr 1 --min 8

.PHONY: tdd_multicast
tdd_multicast:
	mkdir -p build
	$(SYS_CC) -I../rtl/ofdm -DTDD_PFX='"sim/build/tdd_multicast"' -P tb_tdd.MULTICAST=1 -P tb_tdd.FRAME_PROFILE=1 -P tb_tdd.PSLOTS=3 -P tb_tdd.M1=2 -P tb_tdd.M2=4 -P tb_tdd.DMOD=0 -P tb_tdd.BAND=24 -P tb_tdd.RUN_US=160000 -P tb_tdd.D01=46 -P tb_tdd.D02=72 -P tb_tdd.D12=31 -o build/tb_multicast.vvp $(VERILOG) tb/tb_tdd.v
	cd .. && $(SYS_RUN) -N sim/build/tb_multicast.vvp > sim/build/tb_multicast.log
	grep '^PASS' build/tb_multicast.log
	cd .. && $(PY) sim/golden/tdd_check.py --prefix sim/build/tdd_multicast --multicast --min 2

.PHONY: cell_align
cell_align:
	mkdir -p build
	iverilog -g2012 -s tb_cell_align -o build/tb_cell_align.vvp ../rtl/modem/kbnn_tx_top.v tb/tb_cell_align.v
	vvp -N build/tb_cell_align.vvp
