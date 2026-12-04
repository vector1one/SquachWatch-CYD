# SquachWatch-CYD — host tests.
#
# The firmware's decoders are pure arithmetic over byte buffers with no
# radio behind them, which means they can be tested on a desktop against
# hand-built packets. That is worth doing precisely because the
# alternative is standing in a field with a drone: an endianness slip in
# a coordinate field produces a plausible-looking wrong answer, not a
# crash, and nothing on the device would ever tell you.
#
#   make          # build and run everything
#   make clean
#
# Include path mirrors sim/Makefile: the sim directory comes first so
# <Arduino.h> and friends resolve to its shims rather than to an ESP32
# core that is not installed on a build machine.

SRC  := ../src
INC  := ../include
SIM  := ../sim
OUT  := out

CXX      ?= g++
CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter \
            -I$(SIM) -I$(INC)

TESTS := remote_id_test ibeacon_test signatures_test emitter_roundtrip_test ignore_list_test hacker_test pwnagotchi_test shim_fidelity_test squachmesh_test qwerty_test meshmsg_test device_info_test security_test emote_script_test blackbox_test bingo_test hunt_test bgretire_test autoquiet_test framepush_test touchfit_test logindex_test dex_test regulars_test spam_test gnss_test sd_row_test wigle_test wardrive_test wardrive_seen_test privacy_test mesh_airtime_test mesh_tx_policy_test mesh_appearance_test mesh_visit_appearance_test rawkind_test huntswap_test adfields_test myalerts_test places_test alert_skin_test goblin_test encounters_test

# Only the units under test get linked in. Pulling the whole firmware
# would drag in TFT_eSPI, NimBLE and the UI, and a test that needs a
# display driver to check a coordinate is not a test anybody runs.
remote_id_test_SRCS          := $(SRC)/remote_id.cpp
alert_skin_test_SRCS         := $(SRC)/alert_skin_roles.cpp
ibeacon_test_SRCS            := $(SRC)/signatures.cpp
signatures_test_SRCS         := $(SRC)/signatures.cpp
emitter_roundtrip_test_SRCS  := $(SRC)/remote_id.cpp
ignore_list_test_SRCS        := $(SRC)/ignore_list.cpp
myalerts_test_SRCS           := $(SRC)/my_alerts.cpp
hacker_test_SRCS             := $(SRC)/signatures.cpp
pwnagotchi_test_SRCS         := $(SRC)/signatures.cpp
goblin_test_SRCS             := $(SRC)/goblin.cpp
encounters_test_SRCS         := $(SRC)/encounters.cpp
encounters_test_FLAGS        := -DENCOUNTERS_DICE_ONLY=1
squachmesh_test_SRCS         := $(SRC)/squachmesh.cpp
# The codec is #if SQUACH_MESH so it stays out of every shipping board.
# The test is the one place that wants it compiled regardless of build env.
squachmesh_test_FLAGS        := -DSQUACH_MESH=1
qwerty_test_SRCS             := $(SRC)/qwerty.cpp
qwerty_test_FLAGS            := -DSQUACH_MESH=1
# The protocol without the cipher -- see the top of meshmsg_test.cpp.
meshmsg_test_SRCS            := $(SRC)/meshmsg.cpp $(SRC)/meshwords.cpp
meshmsg_test_FLAGS           := -DSQUACH_MESH=1
# The emote scripts' tables and the setup byte's arithmetic.
emote_script_test_SRCS       := $(SRC)/emote_script.cpp
emote_script_test_FLAGS      := -DSQUACH_MESH=1
# The pages against the signature tables and the emulator's profiles.
device_info_test_SRCS        := $(SRC)/device_info.cpp $(SRC)/signatures.cpp
# The lock's arithmetic, through the sim's Preferences shim.
security_test_SRCS           := $(SRC)/security.cpp $(SRC)/ignore_list.cpp
# The rings, on the emulator's RAM flash. The two clock calls it makes are
# stubbed in the test.
blackbox_test_SRCS           := $(SRC)/blackbox.cpp $(SRC)/gnss.cpp
blackbox_test_FLAGS          := -DBLACKBOX_TEST
# One LOG row per device, over the same RAM flash.
logindex_test_SRCS           := $(SRC)/blackbox.cpp $(SRC)/gnss.cpp $(SRC)/log_index.cpp
# The DEX's cards and the record, through the Preferences shim; the clock is stubbed.
dex_test_SRCS                := $(SRC)/dex.cpp $(SIM)/detection_sim.cpp $(SRC)/remote_id.cpp $(SRC)/places.cpp
# The neighbours table; the clock is stubbed.
regulars_test_SRCS           := $(SRC)/regulars.cpp
# Places, the trail over them, and the AirTag status byte it reads.
places_test_SRCS             := $(SRC)/places.cpp $(SRC)/signatures.cpp
# The card: winnable, and it keeps what it earned. The clock is stubbed in
# the test; the engine comes along for its lifetime counts.
bingo_test_SRCS              := $(SRC)/bingo.cpp $(SIM)/detection_sim.cpp $(SRC)/remote_id.cpp $(SRC)/places.cpp
bingo_test_FLAGS             := -DSQUACH_MESH=1
# An unfinished egg hunt, through the settings store. Theme and Clock are
# stubbed in the test; settings.cpp only calls a handful of each.
autoquiet_test_SRCS       := $(SIM)/detection_sim.cpp $(SRC)/remote_id.cpp $(SRC)/places.cpp
bgretire_test_SRCS := $(SRC)/settings.cpp
hunt_test_SRCS               := $(SRC)/settings.cpp
privacy_test_SRCS            := $(SRC)/settings.cpp
huntswap_test_SRCS           := $(SIM)/detection_sim.cpp $(SRC)/remote_id.cpp $(SRC)/places.cpp
# Header-only, both: the colour arithmetic the overlapped frame push
# builds its table from is inline in frame_push.h, and the shim under
# test IS sim/TFT_eSPI.h.
framepush_test_SRCS          :=
shim_fidelity_test_SRCS      :=
# The touch mapping is plain arithmetic in touch_fit.h.
touchfit_test_SRCS           :=
# The flood rules are plain arithmetic in spam_watch.h.
spam_test_SRCS               :=
# The GPS sentences, and the WiGLE file with the WiFi security it writes.
gnss_test_SRCS               := $(SRC)/gnss.cpp
# The SD log's row: the time, and the position columns a GPS build adds.
sd_row_test_SRCS             := $(SRC)/sd_row.cpp
wigle_test_SRCS              := $(SRC)/wardrive_fmt.cpp $(SRC)/wifi_auth.cpp
# Wardrive capture and storage, on the emulator's RAM flash.
wardrive_test_SRCS           := $(SRC)/wardrive.cpp $(SRC)/gnss.cpp
# The CYD GPS builds' 256-entry repeat table; the file is empty without CYD_GPS.
wardrive_seen_test_SRCS      := $(SRC)/wardrive_seen.cpp
wardrive_seen_test_FLAGS     := -DCYD_GPS=1
# The LoRa decoders' AES, SHA-256, CMAC, HMAC and CRCs, against published vectors.
# Meshtastic: the header, the channel hashes, the cipher round trip, the payloads.
# MeshCore: the frame, adverts, the Public and hashtag channels' seal, traces.
# LoRaWAN: the envelope, the registry, MAC commands, the MIC and cipher on a published vector, the beacon.
# LoRa APRS, MeshCom and FANET: plaintext, so every field is a coordinate that must land where it says.
# The channel list across a reboot, through the settings store and the
# Preferences shim's real file. Theme and Clock are stubbed in the test, the
# way hunt_test does it -- settings.cpp only calls a handful of each.
# Time on air and the duty ceilings: the profile table's numbers, against the
# reference values in docs/LORA.md.
# The offline half of node enrichment: grid squares, the DXCC prefix table and
# callsign extraction. Pure arithmetic and string work over the node row, which
# is the whole reason it is a separate file from the queue that uses it.
# The queue, the cache, the request log and both response parsers, with a
# canned transport in place of the socket. The transport is the only part of
# that file a desktop cannot reach, which is why it is the only part behind a
# pointer.
# The scanner that implements the allow-list for both online sources. Its own
# test, because a fix to the escape handling has to be checkable without going
# through a response parser to reach it.
# The MeshCore adverts feed: the parser, the allow-list, the prefix a node row
# pins down, and the ambiguous match that is the whole reason it has three
# answers. Enrich comes along for the request log and the canned transport.
# The node table, fed by every decoder. The survey and the message ring come
# along because heard() feeds the survey and two of the decoders feed the ring:
# that is the point -- the DIRECT/VIA rule is decided in exactly one place and
# the survey is downstream of it, not a second copy of it.
# The antenna survey's arithmetic on its own: the median, the paired delta, the
# sign test and every case whose job is to say "this is not a measurement". No
# decoder and no radio -- noteDirect() takes the two numbers a reading is, which
# is the whole of what lora_nodes.cpp hands it.
# The message ring: newest-first indexing over a wrap, the per-channel filter,
# and the fixed fields a long line must not run past.
# The name on the air: typed, nickname or SQUACHY, and the SQWT short-name rule.

# SquachEmit's shot lists against the tables here, when that repository sits
# beside this one (I:\GitHub\SquachWatch-CYD\SquachEmit on the bench). CI
# checks out only this repository, so there the test simply is not built.
EMIT := ../../SquachEmit
ifneq ($(wildcard $(EMIT)/src/emit_shots.cpp),)
TESTS += emitter_sync_test
emitter_sync_test_SRCS       := $(SRC)/signatures.cpp $(EMIT)/src/emit_shots.cpp $(EMIT)/src/emit_data.cpp
emitter_sync_test_FLAGS      := -I$(EMIT)/include
endif

# HUMAN SENSING's chest signal (VITALS, the S3 boards) through its 8-bit input.
TESTS += chestsig_test
chestsig_test_SRCS  := $(SRC)/sense_cyd/csi_vitals.cpp
chestsig_test_FLAGS := -DSENSE_MODEL_HOST=1
# ...and its motion model on the classic ESP32's int8 readings: the tones,
# their order, the phase line, and a still room against a walk.
TESTS += csi_motion_test
csi_motion_test_SRCS  := $(SRC)/sense_cyd/csi_motion_model.cpp
csi_motion_test_FLAGS := -DSENSE_CYD_APP=1

.PHONY: all clean
all: $(addprefix run-,$(TESTS))

$(OUT):
	@mkdir -p $(OUT)

define TEST_rule
$(OUT)/$(1): $(1).cpp $$($(1)_SRCS) | $(OUT)
	@$$(CXX) $$(CXXFLAGS) $$($(1)_FLAGS) -o $$@ $$< $$($(1)_SRCS)

.PHONY: run-$(1)
run-$(1): $(OUT)/$(1)
	@./$(OUT)/$(1)
endef

$(foreach t,$(TESTS),$(eval $(call TEST_rule,$(t))))

clean:
	@rm -rf $(OUT)

# ---- the real cipher, opt-in ------------------------------------------------
# meshcrypto.cpp against the host's own mbedtls. NOT in TESTS above and not run
# by plain `make`, because it needs libmbedtls-dev and CI does not have it. A
# test that quietly skipped itself when the header was missing would report
# green for a check that never ran, which is worse than not having it.
#
#   sudo apt-get install libmbedtls-dev
#   make -C test crypto
#
# It is meaningful only for the mbedtls 3 path -- which is exactly the one the
# ESP32-C5 environment introduced and which no other test compiles. See the
# header comment in meshcrypto_test.cpp.
CRYPTO_SRCS := meshcrypto_test.cpp $(SRC)/meshcrypto.cpp $(SRC)/meshmsg.cpp $(SRC)/meshwords.cpp
CRYPTO_OBJS := $(addprefix $(OUT)/crypto/,$(notdir $(CRYPTO_SRCS:.cpp=.o)))

crypto: $(OUT)/meshcrypto_test
	@$(OUT)/meshcrypto_test

# Each source gets its OWN object and its own .d, which is the only way the
# header dependencies are correct. Compiling all four in one g++ call writes a
# single .d that every translation unit overwrites in turn, so it ends up
# listing the last file's headers and nothing else -- meshmsg_vectors.h and
# mbedtls_compat.h were both invisible that way, and both mutation tests of
# this suite passed against a stale binary until it was split up.
#
# The TEST_rule above has the same gap (it lists only .cpp prerequisites), so
# editing a header and re-running `make` re-runs the previous build there too.
# Not changed here: that would alter how every other test builds.
$(OUT)/crypto:
	@mkdir -p $(OUT)/crypto

$(OUT)/crypto/%.o: %.cpp | $(OUT)/crypto
	$(CXX) $(CXXFLAGS) -MMD -MP -DSQUACH_MESH=1 -c -o $@ $<

$(OUT)/crypto/%.o: $(SRC)/%.cpp | $(OUT)/crypto
	$(CXX) $(CXXFLAGS) -MMD -MP -DSQUACH_MESH=1 -c -o $@ $<

$(OUT)/meshcrypto_test: $(CRYPTO_OBJS)
	$(CXX) -o $@ $^ -lmbedcrypto

-include $(CRYPTO_OBJS:.o=.d)

.PHONY: crypto

# SquachMesh PASSIVE primary-advertisement regression suite
mesh_airtime_test_SRCS       :=
mesh_tx_policy_test_SRCS     :=
mesh_appearance_test_SRCS    := $(SRC)/squachmesh.cpp
mesh_appearance_test_FLAGS   := -DSQUACH_MESH=1
mesh_primary_transport_test_SRCS  := $(SRC)/meshmsg.cpp $(SRC)/meshwords.cpp $(SRC)/squachmesh.cpp
mesh_primary_transport_test_FLAGS := -DSQUACH_MESH=1
mesh_visit_appearance_test_SRCS :=
mesh_visit_appearance_test_FLAGS := -DSQUACH_MESH=1
