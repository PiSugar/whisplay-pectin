/* The early depth test: the setting of each render job, decoded, and the flag of each shader. The first
 * argument is a directory for the compiled shaders, to run it with an empty cache and then with a full one. */
#include "mfcs.c"
#include "mfv3d_offline.h"

#include <dirent.h>
#include "broadcom/compiler/v3d_compiler.h"

#define __gen_user_data void
#define __gen_address_type uint32_t
#define __gen_address_offset(reloc) (*(reloc))
#define __gen_emit_reloc(cl, reloc)
#define __gen_unpack_address(cl, s, e) (__gen_unpack_uint(cl, s, e) << (31 - (e - s)))
#include "broadcom/common/v3d_macros.h"
#include "broadcom/cle/v3dx_pack.h"

static struct mf_offline gpu;
static uint8_t bc[1 << 16];
static size_t bc_size;
static struct mf_bo *memory;
static char err[512];
static unsigned failures;
#define CHECK(c, ...)                                                       \
   do {                                                                     \
      if (!(c)) {                                                           \
         failures++;                                                        \
         printf("FAIL line %d: ", __LINE__);                                \
         printf(__VA_ARGS__);                                               \
         puts("");                                                          \
      }                                                                     \
   } while (0)

enum { NEVER, LESS, EQUAL, LEQUAL, GREATER, NOTEQUAL, GEQUAL, ALWAYS };   /* MTLCompareFunction */
enum { OFF, LT, GT };
static const char *const setting[] = { "off", "less", "greater" };
enum { D16 = 250, D32 = 252, D32S8 = 260 };

struct step {
   const char *fragment;
   uint8_t compare;
   bool stencil, stencil_back;    /* the face counts depth failures; else the stencil test changes nothing */
   bool split;                    /* a barrier follows, which ends the GPU's job */
};

static struct mfrp_pipeline *
pipeline(const char *fragment, uint32_t depth, uint32_t samples)
{
   const struct mfrp_pipeline_desc d = {
      .vs_bitcode = bc, .vs_size = bc_size, .vs_name = "position",
      .fs_bitcode = bc, .fs_size = bc_size, .fs_name = fragment,
      .color[0] = { .pixel_format = 70, .write_mask = 15 },
      .depth_format = depth, .stencil_format = depth == D32S8 ? depth : 0,
      .rasterization_enabled = 1, .sample_count = samples,
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   if (!p) {
      printf("%s: %s\n", fragment, err);
      exit(1);
   }
   return p;
}

static unsigned
job_setting(const struct mf_submit_cl *cl)
{
   for (uint32_t i = 0; i < gpu.bo_count; i++) {
      const struct mf_bo *bo = gpu.bos[i];
      if (!bo || !bo->map || cl->rcl_start < bo->offset || cl->rcl_start >= bo->offset + bo->size)
         continue;
      const uint8_t *p = (const uint8_t *)bo->map + (cl->rcl_start - bo->offset);
      struct V3D71_TILE_RENDERING_MODE_CFG_COMMON c;
      if (*p != V3D71_TILE_RENDERING_MODE_CFG_COMMON_opcode)
         break;
      V3D71_TILE_RENDERING_MODE_CFG_COMMON_unpack(p, &c);
      return c.early_z_disable ? OFF : c.early_z_test_and_update_direction == EARLY_Z_DIRECTION_GT_GE ? GT : LT;
   }
   printf("no common configuration\n");
   exit(1);
}

static unsigned submitted[MF_OFFLINE_MAX_SUBMITS];

/* The jobs of a split pass share their memory: decode each one as it is submitted. */
static bool
submit(void *ctx, const struct mf_submit_cl *cl)
{
   const uint32_t i = gpu.cl_count;
   if (i < MF_OFFLINE_MAX_SUBMITS)
      submitted[i] = job_setting(cl);
   return mf_offline_ops.submit_cl(ctx, cl);
}

/* Draws the steps in one pass and compares the setting of each job. */
static void
pass(const char *name, uint32_t width, uint32_t height, uint32_t depth, uint32_t samples, bool load,
     bool store, const struct step *steps, unsigned n, const unsigned *want, unsigned jobs)
{
   const uint32_t f = samples == 4 ? 2 : 1, w = f * width, h = f * height, color_pitch = (w * 4 + 63) & ~63u;
   struct mfrp_pass_desc pd = {
      .width = width, .height = height, .samples = samples,
      .color[0] = { .pixel_format = 70, .handle = memory->handle, .va = memory->offset, .width = width,
                    .height = height, .pitch = color_pitch, .load = 2, .store = 1 },
   };
   if (depth)
      pd.depth = (struct mfrp_attachment){
         .pixel_format = depth, .handle = memory->handle, .va = memory->offset, .offset = 1 << 20, .width = width,
         .height = height, .pitch = depth == D32S8 ? mfrp_zs_pitch(w, h) : (w * (depth == D16 ? 2 : 4) + 63) & ~63u,
         .load = load ? 1 : 2, .store = store, .clear = { 1 },
      };
   if (depth == D32S8)
      pd.stencil = pd.depth;
   const uint32_t first = gpu.cl_count;
   struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(ps, "%s: %s", name, err);
   if (!ps)
      return;
   for (unsigned i = 0; i < n; i++) {
      const struct mfrp_stencil_face none = { ALWAYS, 0, 0, 2, 255, 255 }, fails = { ALWAYS, 0, 3, 0, 255, 255 };
      const struct mfrp_draw_state st = {
         .pipeline = pipeline(steps[i].fragment, depth, samples),
         .viewport = { 0, 0, width, height, 0, 1 },
         .depth_compare = steps[i].compare, .depth_write = 1,
         .stencil_enabled = depth == D32S8,
         .stencil_front = steps[i].stencil ? fails : none,
         .stencil_back = steps[i].stencil || steps[i].stencil_back ? fails : none,
      };
      const struct mfrp_draw draw = { .primitive = 3, .vertex_count = 3, .instance_count = 1 };
      CHECK(mfrp_draw(ps, &st, &draw, err, sizeof(err)), "%s: %s", name, err);
      if (steps[i].split)
         CHECK(mfrp_pass_barrier(ps, err, sizeof(err)), "%s: %s", name, err);
   }
   CHECK(mfrp_pass_end(ps, NULL, err, sizeof(err)), "%s: %s", name, err);
   CHECK(gpu.cl_count - first == jobs, "%s: %u jobs instead of %u", name, gpu.cl_count - first, jobs);
   for (unsigned i = 0; i < jobs && first + i < gpu.cl_count; i++) {
      const unsigned got = submitted[first + i];
      CHECK(got == want[i], "%s, job %u: early depth test %s instead of %s", name, i + 1, setting[got], setting[want[i]]);
   }
}

#define ONE(name, want, ...) \
   pass(name, 64, 64, D32, 1, false, true, (const struct step[]){ __VA_ARGS__ }, \
        ARRAY_SIZE(((const struct step[]){ __VA_ARGS__ })), &(const unsigned){ want }, 1)
#define WITH_STENCIL(name, want, ...) \
   pass(name, 64, 64, D32S8, 1, false, true, &(const struct step){ __VA_ARGS__ }, 1, &(const unsigned){ want }, 1)
#define SIZE(name, w, h, depth, samples, load, want) \
   pass(name, w, h, depth, samples, load, true, &(const struct step){ "plain", LESS }, 1, &(const unsigned){ want }, 1)

static void
passes(void)
{
   ONE("less", LT, { "plain", LESS });
   ONE("less or equal", LT, { "plain", LEQUAL });
   ONE("greater", GT, { "plain", GREATER });
   ONE("greater or equal", GT, { "plain", GEQUAL });
   ONE("equal", LT, { "plain", EQUAL });
   ONE("never", LT, { "plain", NEVER });
   ONE("not equal", OFF, { "plain", NOTEQUAL });
   ONE("always", OFF, { "plain", ALWAYS });
   ONE("less, then greater", LT, { "plain", LESS }, { "plain", GREATER });
   ONE("greater, then less", GT, { "plain", GREATER }, { "plain", LESS });
   ONE("always, then less", LT, { "plain", ALWAYS }, { "plain", LESS });
   ONE("greater, then always", GT, { "plain", GREATER }, { "plain", ALWAYS });
   ONE("equal, then greater", GT, { "plain", EQUAL }, { "plain", GREATER });
   ONE("greater, then equal", GT, { "plain", GREATER }, { "plain", EQUAL });
   ONE("a shader that writes depth", OFF, { "writes_depth", LESS });
   ONE("a shader that writes depth, then greater", GT, { "writes_depth", LESS }, { "plain", GREATER });
   ONE("a shader that discards", LT, { "discards", LESS });
   pass("no depth attachment", 64, 64, 0, 1, false, true, &(const struct step){ "plain", LESS }, 1,
        &(const unsigned){ OFF }, 1);

   WITH_STENCIL("a stencil test that changes nothing when depth fails", LT, "plain", LESS);
   WITH_STENCIL("a stencil test that counts depth failures", OFF, "plain", LESS, .stencil = true);
   WITH_STENCIL("the same for back faces only", OFF, "plain", LESS, .stencil_back = true);

   /* loaded depth (GFXH-1918), and 4 samples in rows */
   SIZE("loaded depth, 64x64", 64, 64, D32, 1, true, LT);
   SIZE("loaded depth, 65x64", 65, 64, D32, 1, true, OFF);
   SIZE("loaded depth, 64x65", 64, 65, D32, 1, true, OFF);
   SIZE("cleared depth, 65x65", 65, 65, D32, 1, false, LT);
   SIZE("loaded 32-bit depth, 4 samples", 64, 64, D32, 4, true, OFF);
   SIZE("loaded 32-bit depth with stencil, 4 samples", 64, 64, D32S8, 4, true, OFF);
   SIZE("cleared 32-bit depth, 4 samples", 64, 64, D32, 4, false, LT);
   SIZE("loaded 16-bit depth, 4 samples", 64, 64, D16, 4, true, OFF);
   SIZE("cleared 16-bit depth, 4 samples", 64, 64, D16, 4, false, LT);
   SIZE("loaded 16-bit depth", 64, 64, D16, 1, true, LT);
   /* The second job of a pass loads what the first one stored, and starts with a direction of its own. */
   const struct step split[] = { { "plain", LESS, .split = true }, { "plain", GREATER } };
   pass("split, 64x64", 64, 64, D32, 1, false, true, split, 2, (const unsigned[]){ LT, GT }, 2);
   pass("split, 65x64", 65, 64, D32, 1, false, true, split, 2, (const unsigned[]){ LT, OFF }, 2);

   /* An app's depth texture is stored in rows. Depth that isn't stored is kept in tiles between the jobs. */
   static const struct {
      const char *name;
      uint32_t depth, samples;
      bool store;
      unsigned second;
   } layouts[] = {
      { "32-bit depth, 1 sample, from rows", D32, 1, true, GT },
      { "32-bit depth, 4 samples, from rows", D32, 4, true, OFF },
      { "32-bit depth, 4 samples, from tiles", D32, 4, false, GT },
      { "32-bit depth with stencil, 1 sample, from rows", D32S8, 1, true, GT },
      { "32-bit depth with stencil, 4 samples, from rows", D32S8, 4, true, OFF },
      { "32-bit depth with stencil, 4 samples, from tiles", D32S8, 4, false, GT },
   };
   for (unsigned i = 0; i < ARRAY_SIZE(layouts); i++) {
      const unsigned want[] = { LT, layouts[i].second };
      pass(layouts[i].name, 64, 64, layouts[i].depth, layouts[i].samples, false, layouts[i].store, split, 2, want, 2);
   }
}

static void
shaders(void)
{
   static const struct {
      const char *name;
      bool late;
   } cases[] = {
      { "plain", false }, { "discards", true }, { "writes_depth", true },
   };
   for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
      struct mfrp_pipeline *p = pipeline(cases[i].name, D32, 1);
      struct mfrp_pass_desc pd = {
         .width = 64, .height = 64,
         .color[0] = { .pixel_format = 70, .handle = memory->handle, .va = memory->offset, .width = 64, .height = 64,
                       .pitch = 256, .load = 2, .store = 1 },
         .depth = { .pixel_format = D32, .handle = memory->handle, .va = memory->offset, .offset = 1 << 20,
                    .width = 64, .height = 64, .pitch = 256, .load = 2, .store = 1 },
      };
      const struct mfrp_draw_state st = {
         .pipeline = p, .viewport = { 0, 0, 64, 64, 0, 1 }, .depth_compare = LESS, .depth_write = 1,
      };
      const struct mfrp_draw draw = { .primitive = 3, .vertex_count = 3, .instance_count = 1 };
      struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
      CHECK(ps && mfrp_draw(ps, &st, &draw, err, sizeof(err)), "%s: %s", cases[i].name, err);
      CHECK(ps && mfrp_pass_end(ps, NULL, err, sizeof(err)), "%s: %s", cases[i].name, err);
      CHECK(p->variants, "%s: not compiled", cases[i].name);
      if (!p->variants)
         continue;
      const struct v3d_fs_prog_data *fs = (const void *)p->variants->rp.fs.prog_data;
      CHECK(fs->disable_ez == cases[i].late, "%s: early depth test %s", cases[i].name,
            fs->disable_ez ? "turned off" : "allowed");
   }
}

static unsigned
entries(const char *dir)
{
   unsigned n = 0;
   DIR *d = opendir(dir);
   for (struct dirent *e; d && (e = readdir(d));)
      n += e->d_name[0] != '.';
   if (d)
      closedir(d);
   return n;
}

int
main(int argc, char **argv)
{
   mf_offline_init(&gpu);
   FILE *f = fopen("early_depth.bc", "rb");
   struct mf_backend_ops ops = mf_offline_ops;
   ops.submit_cl = submit;
   if (argc != 2 || !f || !mfcs_init_backend(&ops, &gpu) || !mfcs_set_shader_cache_dir(argv[1]))
      return 1;
   bc_size = fread(bc, 1, sizeof(bc), f);
   fclose(f);
   memory = mf_bo_create(&g_dev, 4 << 20, "memory");
   const unsigned before = entries(argv[1]);
   shaders();
   passes();
   const unsigned after = entries(argv[1]);
   CHECK(after && (!before || after == before), "%u stored shaders, then %u", before, after);
   if (!failures)
      printf("PASS early depth test: directions, exceptions and shaders (%s cache)\n",
             before ? "full" : "empty");
   return failures != 0;
}
