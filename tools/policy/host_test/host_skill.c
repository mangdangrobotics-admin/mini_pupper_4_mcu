/* Host test for the skill contract (docs/RL_SKILL_CONTRACT.md) in main/rl/policy_core.c.
 *
 *   host_skill selftest                 version 1 programs: the block-built input is bit for bit the old code's,
 *                                       for every flag combination and history length, on random data
 *   host_skill check <file.mpxp> ...    each file: parsed, its program shown, its input compared with the old code's
 *                                       (version 1, or a version 2 file whose inputs are a version 1 layout)
 *   host_skill same <v1.mpxp> <v2.mpxp> the same policy in both formats: same network, fixtures, decoder and input
 *   host_skill parse <file.mpxp>        "ok ..." or "refused: <why>" (exit 1): for the exporter's tests
 *
 * The old code (pol_observe() and pol_hist_stack() before the skill contract, and policy_run.cc's choice of what
 * goes into the three command inputs) is copied here verbatim as the reference. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "policy_core.h"

/* ── the reference: the code before the skill contract ───────────────── */

static void ref_observe(const double gyro_body[3], const double gravity_body[3], const double cmd[3],
                        const double pos_rel[POL_N], const double vel[POL_N], const double prev_action[POL_ACT],
                        float obs[POL_OBS])
{
    for (int i = 0; i < 3; ++i) {
        obs[i] = (float)gyro_body[i];
        obs[3 + i] = (float)gravity_body[i];
        obs[6 + i] = (float)cmd[i];
    }
    for (int i = 0; i < POL_N; ++i) {
        obs[9 + i] = (float)pos_rel[i];
        obs[21 + i] = (float)vel[i];
        obs[33 + i] = (float)prev_action[i];
    }
}

typedef struct {
    float frames[POL_HIST_MAX][POL_OBS];
    int   length;
    bool  primed;
} ref_hist_t;

static void ref_hist_reset(ref_hist_t *s, int length)
{
    memset(s, 0, sizeof(*s));
    s->length = length < 1 ? 1 : (length > POL_HIST_MAX ? POL_HIST_MAX : length);
}

static void ref_hist_stack(ref_hist_t *s, const float obs[POL_OBS], float *out)
{
    static const int term_start[7] = { 0, 3, 6, 9, 21, 33, 45 };
    const int L = s->length;
    if (!s->primed) {
        for (int k = 0; k < L; ++k) memcpy(s->frames[k], obs, sizeof(float) * POL_OBS);
        s->primed = true;
    } else {
        memmove(s->frames[0], s->frames[1], sizeof(float) * POL_OBS * (size_t)(L - 1));
        memcpy(s->frames[L - 1], obs, sizeof(float) * POL_OBS);
    }
    int o = 0;
    for (int t = 0; t < 6; ++t) {
        const int a = term_start[t], n = term_start[t + 1] - a;
        for (int k = 0; k < L; ++k) {
            memcpy(out + o, s->frames[k] + a, sizeof(float) * (size_t)n);
            o += n;
        }
    }
}

/* policy_run.cc policy_step() before the skill contract: the command inputs after the flags' overrides. */
static void ref_cmd_slots(const mpxp_header_t *h, bool has_dec, const double cmd[3], const double phase[3],
                          double out[3])
{
    memcpy(out, cmd, sizeof(double) * 3);
    if ((h->flags & MPXP_FLAG_GETUP) && has_dec) {
        memcpy(out, phase, sizeof(double) * 3);
    } else if (h->flags & MPXP_FLAG_GETUP) {
        out[0] = out[1] = out[2] = 0.0;
        if ((h->flags & MPXP_FLAG_GETUP_PHASE) && h->cmd_max[0] > 0.0f) memcpy(out, phase, sizeof(double) * 3);
    }
    if (h->flags & MPXP_FLAG_CLIMB) memcpy(out, phase, sizeof(double) * 3);
}

/* ── random data ─────────────────────────────────────────────────────── */

static uint32_t s_rng = 12345u;
static double rnd(void)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return ((double)(s_rng >> 8) / 16777216.0) * 2.0 - 1.0;
}

/* One program against the reference over `steps` steps of random data. Returns the number of differing steps. */
static int compare(const mpxp_header_t *h, bool has_dec, const pol_prog_t *prog, int steps, bool quiet)
{
    const int L = pol_history(h);
    if (prog->frame != POL_OBS) {
        if (!quiet) printf("  input is %d floats, not a version 1 layout: nothing to compare\n", prog->frame);
        return 0;
    }
    pol_hist_t hs;
    ref_hist_t rs;
    pol_hist_reset(&hs, L);
    ref_hist_reset(&rs, L);
    static float a[POL_IN_MAX], b[POL_IN_MAX];
    int bad = 0;
    for (int t = 0; t < steps; ++t) {
        double pos[POL_N], vel[POL_N], prev[POL_ACT];
        pol_obs_src_t src;
        memset(&src, 0, sizeof(src));
        for (int i = 0; i < 3; ++i) {
            src.gyro[i] = rnd() * 3.0;
            src.gravity[i] = rnd();
            src.cmd[i] = rnd() * 0.12;
            src.phase[i] = rnd();
        }
        for (int i = 0; i < POL_N; ++i) {
            pos[i] = rnd() * 1.5;
            vel[i] = rnd() * 10.0;
            prev[i] = rnd() * 2.0;
        }
        src.t_s = t * 0.02;
        src.heading_err = rnd();
        src.pos = pos;
        src.vel = vel;
        src.prev_action = prev;

        double slots[3];
        ref_cmd_slots(h, has_dec, src.cmd, src.phase, slots);
        float o_ref[POL_OBS], o_new[POL_OBS_MAX];
        ref_observe(src.gyro, src.gravity, slots, pos, vel, prev, o_ref);
        pol_observe_prog(prog, &src, o_new);
        if (L > 1) {
            ref_hist_stack(&rs, o_ref, a);
            pol_hist_stack_prog(&hs, prog, o_new, b);
        } else {
            memcpy(a, o_ref, sizeof(o_ref));
            memcpy(b, o_new, sizeof(float) * POL_OBS);
        }
        if (memcmp(a, b, sizeof(float) * (size_t)(POL_OBS * L)) != 0) ++bad;
    }
    return bad;
}

static void show_prog(const pol_prog_t *p)
{
    printf("  inputs:");
    for (int k = 0; k < p->n; ++k) {
        if (p->id[k] == POL_IN_CLOCK || p->id[k] == POL_IN_ZERO)
            printf(" %s:%g", pol_input_name(p->id[k]), (double)p->param[k]);
        else
            printf(" %s", pol_input_name(p->id[k]));
    }
    printf(" (%d floats)\n", p->frame);
}

static void *load(const char *path, size_t *len)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "%s: cannot open\n", path);
        exit(2);
    }
    fseek(fp, 0, SEEK_END);
    *len = (size_t)ftell(fp);
    fseek(fp, 0, SEEK_SET);
    void *buf = aligned_alloc(16, (*len + 15) / 16 * 16);
    if (fread(buf, 1, *len, fp) != *len) exit(2);
    fclose(fp);
    return buf;
}

static const char *MODE[] = { "continuous", "oneshot", "after_fall" };
static const char *CMD[] = { "none", "velocity", "heading" };
static const char *UI[] = { "stick", "forward", "start_stop" };

/* ── the commands ────────────────────────────────────────────────────── */

static int selftest(void)
{
    static const uint32_t FLAGS[] = {
        0, MPXP_FLAG_OMNI, MPXP_FLAG_HEADING, MPXP_FLAG_GETUP, MPXP_FLAG_GETUP | MPXP_FLAG_GETUP_PHASE,
        MPXP_FLAG_CLIMB, MPXP_FLAG_DECODER | MPXP_FLAG_OMNI,
        MPXP_FLAG_DECODER | MPXP_FLAG_OMNI | MPXP_FLAG_GETUP | MPXP_FLAG_GETUP_PHASE,
    };
    static const int HIST[] = { 0, 1, 2, 3, 5, 10, 16 };
    int cases = 0, failed = 0;
    for (size_t f = 0; f < sizeof(FLAGS) / sizeof(FLAGS[0]); ++f) {
        for (int len0 = 0; len0 < 2; ++len0) {          /* GETUP_PHASE without and with its length */
            for (size_t hk = 0; hk < sizeof(HIST) / sizeof(HIST[0]); ++hk) {
                mpxp_header_t h;
                memset(&h, 0, sizeof(h));
                h.flags = FLAGS[f];
                h.history = (uint32_t)HIST[hk];
                h.cmd_max[0] = len0 ? 4.0f : 0.0f;
                const bool dec = (h.flags & MPXP_FLAG_DECODER) != 0;
                pol_prog_t p;
                pol_program_v1(&h, dec, &p);
                const int bad = compare(&h, dec, &p, 200, true);
                ++cases;
                if (bad) {
                    ++failed;
                    printf("FAIL flags %u history %u: %d of 200 steps differ\n", (unsigned)h.flags,
                           (unsigned)h.history, bad);
                }
            }
        }
    }
    printf("version 1 programs: %d cases (flags x history), %d differ from the old code\n", cases, failed);
    return failed ? 1 : 0;
}

static int check(const char *path)
{
    size_t len;
    void *buf = load(path, &len);
    pol_net_t net;
    const char *err = pol_parse(buf, len, &net);
    printf("%s:\n", path);
    if (err) {
        printf("  refused: %s\n", err);
        free(buf);
        return 1;
    }
    uint32_t mode, cmd, ui;
    pol_skill_kind(&net, &mode, &cmd, &ui);
    printf("  version %u, %s, flags %u, net %u -> ... -> 12, history %d\n", (unsigned)net.h->version, net.h->name,
           (unsigned)net.h->flags, (unsigned)net.h->dims[0], pol_history(net.h));
    printf("  skill: %s, command %s, controls %s", MODE[mode], CMD[cmd], UI[ui]);
    if (net.skill) printf(", \"%s\"", net.skill->title);
    printf("\n");
    show_prog(&net.prog);
    int bad = 0;
    if (net.prog.frame == POL_OBS) {
        /* the reference has no notion of a version 2 file: give it the version 1 program of the same flags */
        pol_prog_t v1;
        pol_program_v1(net.h, net.dec != NULL, &v1);
        if (memcmp(&v1, &net.prog, sizeof(v1)) != 0) {
            printf("  the file's inputs are not its flags' version 1 layout\n");
        } else {
            bad = compare(net.h, net.dec != NULL, &net.prog, 500, false);
            printf("  input vs the old code: %s (%d of 500 steps differ)\n", bad ? "DIFFERENT" : "identical", bad);
        }
    }
    float *work = malloc(sizeof(float) * 2 * (size_t)net.max_width);
    printf("  self-test %.3g over %u fixtures\n", (double)pol_selftest(&net, work), (unsigned)net.h->n_fixtures);
    free(work);
    free(buf);
    return bad ? 1 : 0;
}

static int same(const char *p1, const char *p2)
{
    size_t l1, l2;
    void *b1 = load(p1, &l1), *b2 = load(p2, &l2);
    pol_net_t n1, n2;
    const char *e1 = pol_parse(b1, l1, &n1), *e2 = pol_parse(b2, l2, &n2);
    if (e1 || e2) {
        printf("refused: %s / %s\n", e1 ? e1 : "-", e2 ? e2 : "-");
        return 1;
    }
    const mpxp_header_t *h1 = n1.h, *h2 = n2.h;
    int bad = 0;
    if (h1->version != MPXP_VERSION || h2->version != MPXP_VERSION_SKILL) {
        printf("expected a version 1 and a version 2 file\n");
        bad = 1;
    }
    /* the header but its version, size and checksum */
    if (memcmp((const uint8_t *)h1 + 16, (const uint8_t *)h2 + 16, MPXP_HEADER_SIZE - 16) != 0) {
        printf("headers differ\n");
        bad = 1;
    }
    /* everything after the header up to the version 1 file's end: layers, fixtures, climb and decoder blocks */
    if (l2 != l1 + sizeof(mpxp_skill_t) ||
        memcmp((const uint8_t *)b1 + MPXP_HEADER_SIZE, (const uint8_t *)b2 + MPXP_HEADER_SIZE, l1 - MPXP_HEADER_SIZE)) {
        printf("network, fixtures or decoder block differ\n");
        bad = 1;
    }
    if (memcmp(&n1.prog, &n2.prog, sizeof(n1.prog)) != 0) {
        printf("inputs differ\n");
        bad = 1;
    }
    uint32_t m1, c1, u1, m2, c2, u2;
    pol_skill_kind(&n1, &m1, &c1, &u1);
    pol_skill_kind(&n2, &m2, &c2, &u2);
    if (m1 != m2 || c1 != c2 || u1 != u2) {
        printf("skill differs: %s/%s/%s vs %s/%s/%s\n", MODE[m1], CMD[c1], UI[u1], MODE[m2], CMD[c2], UI[u2]);
        bad = 1;
    }
    printf("%s = %s: %s\n", p1, p2, bad ? "DIFFERENT" : "the same policy, the same input");
    return bad;
}

static int parse(const char *path)
{
    size_t len;
    void *buf = load(path, &len);
    pol_net_t net;
    const char *err = pol_parse(buf, len, &net);
    if (err) {
        printf("refused: %s\n", err);
        return 1;
    }
    uint32_t mode, cmd, ui;
    pol_skill_kind(&net, &mode, &cmd, &ui);
    printf("ok version=%u mode=%s command=%s controls=%s frame=%d inputs=", (unsigned)net.h->version, MODE[mode],
           CMD[cmd], UI[ui], net.prog.frame);
    for (int k = 0; k < net.prog.n; ++k) printf("%s%s", k ? "," : "", pol_input_name(net.prog.id[k]));
    if (net.skill)
        printf(" title=%s length=%g settle=%g hold=%g grace=%g stand=%u", net.skill->title,
               (double)net.skill->length_s, (double)net.skill->settle_s, (double)net.skill->hold_in_s,
               (double)net.skill->tilt_grace_s, (unsigned)(net.skill->ui_flags & POL_UI_FLAG_STAND));
    printf("\n");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "selftest") == 0) return selftest();
    if (argc >= 3 && strcmp(argv[1], "check") == 0) {
        int bad = 0;
        for (int i = 2; i < argc; ++i) bad |= check(argv[i]);
        return bad;
    }
    if (argc == 4 && strcmp(argv[1], "same") == 0) return same(argv[2], argv[3]);
    if (argc == 3 && strcmp(argv[1], "parse") == 0) return parse(argv[2]);
    fprintf(stderr, "host_skill selftest | check <file>... | same <v1> <v2> | parse <file>\n");
    return 2;
}
