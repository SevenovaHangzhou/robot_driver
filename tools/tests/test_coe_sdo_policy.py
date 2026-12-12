"""Exercise the IgH patch's real transfer and mailbox builders without a bus."""

import os
from pathlib import Path
import re
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
PATCH = ROOT / "patches/igh/0003-op-sdo-read.patch"


def source(filename):
    # Also run against a complete, patched checkout when available.
    if root := os.environ.get("IGH_COE_SOURCE_ROOT"):
        return (Path(root) / "master" / filename).read_text()
    hunk = PATCH.read_text().split(f"+++ b/master/{filename}\n", 1)[1].split("diff --git", 1)[0]
    return "\n".join(line[1:] for line in hunk.splitlines() if line.startswith((" ", "+")))


def function(text, signature):
    start = re.search(r"^" + re.escape(signature) + r"\([^;{}]*\)\s*\{", text, re.M).start()
    return text[start : text.index("\n}", start) + 2] + "\n"


@pytest.fixture(scope="module")
def policy(tmp_path_factory):
    folder = tmp_path_factory.mktemp("coe")
    mailbox = source("mailbox.c")
    coe = source("fsm_coe.c")
    master = source("fsm_master.c")
    # Compile the actual automatic dictionary selection condition as well as the send gate.
    offset = master.index("|| slave->sdo_dictionary_fetched")
    start = master.rindex("if (", 0, offset)
    guard = master[start : master.index("{", offset)]
    code = (
        PREAMBLE
        + "\n".join(
            [
                function(mailbox, "static uint8_t *ec_mbox_prepare_send"),
                function(mailbox, "int ec_slave_sdo_allowed"),
                function(mailbox, "uint8_t *ec_slave_mbox_prepare_send"),
                function(mailbox, "uint8_t *ec_slave_mbox_prepare_sdo_upload"),
                function(coe, "void ec_fsm_coe_transfer"),
                function(coe, "int ec_fsm_coe_prepare_up"),
                function(coe, "void ec_fsm_coe_up_prepare_segment_request"),
                f"static int fetch_dict(ec_slave_t *slave) {{\n    {guard}{{ return 0; }}\n    return 1;\n}}",
            ]
        )
        + CHECKS
    )
    src = folder / "policy.c"
    src.write_text(code)
    exe = folder / "policy"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", src, "-o", exe], check=True)
    return exe


@pytest.mark.parametrize("state", [0, 1, 2, 3, 4, 8, 0x12, 0x14, 0x18])
def test_transfer_matrix(policy, state):
    subprocess.run([policy, str(state)], check=True)


PREAMBLE = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#undef errno
typedef uint8_t u8;
enum { EC_MBOX_TYPE_COE=3, EC_MBOX_COE=4, EC_SLAVE_STATE_PREOP=2, EC_SLAVE_STATE_OP=8,
       EC_DIR_OUTPUT=1, EC_DIR_INPUT=2, EC_MBOX_HEADER_SIZE=6, HZ=100, EC_WAIT_SDO_DICT=3 };
#define unlikely(x) (x)
#define ERR_PTR(x) ((void *)(intptr_t)(x))
#define PTR_ERR(x) ((int)(intptr_t)(x))
#define IS_ERR(x) ((uintptr_t)(x) >= (uintptr_t)-4095)
#define EC_SLAVE_ERR(...) ((void)0)
#define EC_SLAVE_DBG(...) ((void)0)
#define ec_print_data(...) ((void)0)
#define EC_WRITE_U16(p,v) do { ((u8 *)(p))[0]=(v)&255; ((u8 *)(p))[1]=(v)>>8; } while (0)
#define EC_WRITE_U8(p,v) (*(u8 *)(p)=(v))
typedef struct { u8 data[128]; } ec_datagram_t;
typedef struct { int dir, errno; uint16_t index; u8 subindex; } ec_sdo_request_t;
typedef struct { int debug_level; } ec_master_t;
typedef struct {
    struct { unsigned mailbox_protocols, has_general;
             struct { int enable_sdo_info; } coe_details; } sii;
    unsigned current_state, configured_rx_mailbox_size, configured_rx_mailbox_offset, station_address;
    unsigned sdo_dictionary_fetched, jiffies_preop;
    struct { ec_sdo_request_t *sdo_request; } fsm;
    ec_master_t *master;
} ec_slave_t;
typedef struct {
    ec_slave_t *slave; ec_sdo_request_t *request; void (*state)(void); u8 toggle;
} ec_fsm_coe_t;
static void ec_fsm_coe_error(void) {}
static void ec_fsm_coe_up_start(void) {}
static void ec_fsm_coe_down_start(void) {}
static void ec_fsm_coe_up_request(void) {}
static void ec_fsm_coe_up_seg_request(void) {}
static unsigned queued, jiffies = 1000;
static int ec_datagram_fpwr(ec_datagram_t *d, unsigned s, unsigned o, unsigned n) {
    (void)d; (void)s; (void)o; (void)n; ++queued; return 0;
}
"""

CHECKS = r"""
int main(int argc, char **argv) {
    assert(argc == 2);
    unsigned state = atoi(argv[1]);
    int preop = state == EC_SLAVE_STATE_PREOP, readable = preop || state == EC_SLAVE_STATE_OP;
    ec_master_t master = {0};
    ec_slave_t slave = {.master=&master, .sii={.mailbox_protocols=EC_MBOX_COE},
        .current_state=state, .configured_rx_mailbox_size=128, .station_address=15};
    ec_datagram_t d = {0};
    ec_fsm_coe_t fsm = {0};
    ec_sdo_request_t read = {.dir=EC_DIR_INPUT, .index=0x1234, .subindex=5};
    ec_sdo_request_t other = read, write = {.dir=EC_DIR_OUTPUT};
    slave.fsm.sdo_request = &read;
    assert(fetch_dict(&slave) == preop);
    uint8_t *p = ec_slave_mbox_prepare_send(&slave, &d, EC_MBOX_TYPE_COE, 10);
    assert(preop ? (p == d.data+6 && d.data[0]==10 && d.data[2]==15 && d.data[5]==3)
                 : PTR_ERR(p) == -EPERM);
    assert(queued == (unsigned)preop);
    assert(ec_slave_mbox_prepare_send(&slave, &d, 15, 10) == d.data+6);
    assert(queued == (unsigned)preop + 1);
    ec_fsm_coe_transfer(&fsm, &slave, &other); /* internal read, even during external upload */
    assert(preop ? fsm.state == ec_fsm_coe_up_start : (fsm.state == ec_fsm_coe_error && other.errno == EPERM));
    slave.fsm.sdo_request = &write;
    ec_fsm_coe_transfer(&fsm, &slave, &write);
    assert(preop ? fsm.state == ec_fsm_coe_down_start : (fsm.state == ec_fsm_coe_error && write.errno == EPERM));
    if (!preop) assert(PTR_ERR(ec_slave_mbox_prepare_sdo_upload(&slave, &d, &write)) == -EPERM);

    slave.fsm.sdo_request = &read;
    ec_fsm_coe_transfer(&fsm, &slave, &read);
    assert(readable ? fsm.state == ec_fsm_coe_up_start : (fsm.state == ec_fsm_coe_error && read.errno == EPERM));
    /* Start in OP, then change state before a retry or a segment. */
    slave.current_state = EC_SLAVE_STATE_OP;
    ec_fsm_coe_transfer(&fsm, &slave, &read);
    assert(ec_fsm_coe_prepare_up(&fsm, &d) == 0 && fsm.state == ec_fsm_coe_up_request);
    assert(d.data[8] == 0x40 && d.data[9] == 0x34 && d.data[10] == 0x12 && d.data[11] == 5);
    slave.current_state = state;
    queued = 0;
    read.errno = 0;
    assert(ec_fsm_coe_prepare_up(&fsm, &d) == (readable ? 0 : -EPERM));
    assert(read.errno == (readable ? 0 : EPERM));
    for (int toggle = 0; toggle < 2; ++toggle) {
        fsm.toggle = toggle;
        read.errno = 0;
        ec_fsm_coe_up_prepare_segment_request(&fsm, &d);
        assert(readable ? (fsm.state == ec_fsm_coe_up_seg_request && d.data[8] == (0x60 | toggle << 4))
                        : (fsm.state == ec_fsm_coe_error && read.errno == EPERM));
    }
    assert(queued == (readable ? 3U : 0U));
    slave.current_state = EC_SLAVE_STATE_OP;
    slave.fsm.sdo_request = NULL;
    queued = 0;
    assert(ec_fsm_coe_prepare_up(&fsm, &d) == -EPERM && queued == 0);
    return 0;
}
"""
