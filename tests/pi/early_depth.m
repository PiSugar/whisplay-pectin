// Checks images drawn with the early depth test against a CPU reference, and times overlapping quads. A pixel that
// the GPU skips wrongly shows an older colour. Runs on any Mac. No screen required.
// Wrong pixels go to early_depth-pixels.txt next to the program, with all samples.
// Build with -fobjc-arc -framework Metal -framework Foundation.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

static NSString *source =
    @"#include <metal_stdlib>\nusing namespace metal;\n"
     "struct Quad { float base, dx, dy; uint pattern; float4 color; };\n"
     "struct Size { uint w, h; };\n"
     "vertex float4 corner(uint i [[vertex_id]], constant Quad &q [[buffer(0)]]) {\n"
     " float2 uv = float2(i & 1, i >> 1);\n"
     " return float4(uv.x * 2 - 1, 1 - uv.y * 2, q.base + q.dx * uv.x + q.dy * uv.y, 1); }\n"
     // quads of one pixel
     "vertex float4 dot(uint i [[vertex_id]], uint n [[instance_id]], constant Quad &q [[buffer(0)]],\n"
     " constant Size &s [[buffer(1)]], const device uint2 *at [[buffer(2)]]) {\n"
     " float2 p = float2(at[n] + uint2(i & 1, i >> 1)) / float2(s.w, s.h);\n"
     " return float4(p.x * 2 - 1, 1 - p.y * 2, q.base, 1); }\n"
     "kernel void samples(texture2d_ms<float, access::read> t [[texture(0)]], const device uint2 *at [[buffer(0)]],\n"
     " device float4 *out [[buffer(1)]], uint i [[thread_position_in_grid]]) {\n"
     " for (uint k = 0; k < 4; k++) out[i * 4 + k] = t.read(at[i], k); }\n"
     "fragment float4 paint(constant Quad &q [[buffer(0)]]) { return q.color; }\n"
     "fragment float4 cut(float4 p [[position]], constant Quad &q [[buffer(0)]]) {\n"
     " if ((uint(p.x) + uint(p.y)) & 1) discard_fragment();\n return q.color; }\n"
     // the same as pattern() below
     "struct Out { float4 color [[color(0)]]; float depth [[depth(any)]]; };\n"
     "fragment Out shape(float4 p [[position]], constant Quad &q [[buffer(0)]], constant Size &s [[buffer(1)]]) {\n"
     " uint x = uint(p.x), y = uint(p.y);\n"
     " bool far = ((x / 16) * 7 + (y / 16) * 13 + (x / 16) * (y / 16) * 5 + q.pattern) % 3 == 0;\n"
     " if ((x * 31 + y * 57) % 97 == 0) far = !far;\n"
     " if (x + 1 == s.w || y + 1 == s.h) far = (x + y + q.pattern) & 1;\n"
     " return { q.color, far ? .75f : .25f }; }\n"
     "fragment float4 costly(float4 p [[position]], constant Quad &q [[buffer(0)]]) {\n"
     " float v = p.x * .01f + p.y * .003f + q.color.x;\n"
     " for (int i = 0; i < 32; i++) v = sin(v * 1.7f + q.color.y);\n"
     " return float4(v * .5f + .5f, q.color.yz, 1); }\n";

typedef struct { float base, dx, dy; uint32_t pattern; float color[4]; } Quad;
typedef struct {
    Quad q;
    const char *function;           // paint if NULL
    MTLCompareFunction compare;
    bool keep;                      // no depth write
    float bias;
    float low, high;                // depth bounds, if high is not 0
    bool stencil;                   // counts depth failures, and passes where the count is the reference value
    MTLCompareFunction stencilCompare;
    uint32_t reference;
    MTLScissorRect rect;            // everything if empty
    bool dots;                      // only the pixels of lone()
} Draw;
typedef struct { Draw *draws; int count; double clear; bool buffers; } Pass;

// How the passes of a check follow each other. With a barrier, Pectin ends the GPU's job inside one Metal pass and loads
// the depth again in the next job: from the texture, which is in rows, or from tiled memory of its own if the pass does
// not store its depth. Apple's GPUs have no such barrier. They draw everything in one go.
enum way { PASSES, BARRIER_STORED, BARRIER_NOT_STORED };

enum { LT = MTLCompareFunctionLess, LE = MTLCompareFunctionLessEqual, GT = MTLCompareFunctionGreater,
       GE = MTLCompareFunctionGreaterEqual, EQ = MTLCompareFunctionEqual, NE = MTLCompareFunctionNotEqual,
       ALL = MTLCompareFunctionAlways, NONE = MTLCompareFunctionNever };
#define RED { 1, 0, 0, 1 }
#define GREEN { 0, 1, 0, 1 }
#define WHITE { 1, 1, 1, 1 }
#define YELLOW { 1, 1, 0, 1 }
#define PURPLE { 1, 0, 1, 1 }
#define CYAN { 0, 1, 1, 1 }
#define PASS(clear_, ...) { (Draw[]){ __VA_ARGS__ }, sizeof((Draw[]){ __VA_ARGS__ }) / sizeof(Draw), clear_, false }

static id<MTLDevice> device;
static id<MTLCommandQueue> queue;
static id<MTLLibrary> library;
static int passed, failed, skipped;

static bool lone(uint32_t x, uint32_t y) { return (x * 31 + y * 57) % 97 == 0; }

static bool pattern(uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t seed) {
    bool far = ((x / 16) * 7 + (y / 16) * 13 + (x / 16) * (y / 16) * 5 + seed) % 3 == 0;
    if (lone(x, y)) far = !far;
    if (x + 1 == w || y + 1 == h) far = (x + y + seed) & 1;
    return far;
}

static bool compare(MTLCompareFunction f, double a, double b) {
    switch (f) {
    case LT: return a < b;
    case LE: return a <= b;
    case GT: return a > b;
    case GE: return a >= b;
    case EQ: return a == b;
    case NE: return a != b;
    case ALL: return true;
    default: return false;
    }
}

// Returns nil and the reason if the driver refuses.
static id<MTLRenderPipelineState> pipeline(const char *function, bool dots, MTLPixelFormat depth, NSUInteger samples,
                                           NSString **why) {
    static NSMutableDictionary *cache;
    if (!cache) cache = [NSMutableDictionary new];
    NSString *key = [NSString stringWithFormat:@"%s %d %lu %lu", function, dots, (unsigned long)depth, (unsigned long)samples];
    if (cache[key]) return cache[key];
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = [library newFunctionWithName:dots ? @"dot" : @"corner"];
    d.fragmentFunction = [library newFunctionWithName:@(function)];
    d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
    d.depthAttachmentPixelFormat = depth;
    if (depth == MTLPixelFormatDepth32Float_Stencil8) d.stencilAttachmentPixelFormat = depth;
    d.rasterSampleCount = samples;
    NSError *err = nil;
    id<MTLRenderPipelineState> p = [device newRenderPipelineStateWithDescriptor:d error:&err];
    if (!p) { *why = [NSString stringWithFormat:@"pipeline %s: %@", function, err.localizedDescription]; return nil; }
    return cache[key] = p;
}

static id<MTLDepthStencilState> state(const Draw *draw) {
    MTLDepthStencilDescriptor *d = [MTLDepthStencilDescriptor new];
    d.depthCompareFunction = draw->compare;
    d.depthWriteEnabled = !draw->keep;
    if (draw->stencil) {
        MTLStencilDescriptor *s = [MTLStencilDescriptor new];
        s.stencilCompareFunction = draw->stencilCompare;
        s.depthFailureOperation = MTLStencilOperationIncrementClamp;
        d.frontFaceStencil = d.backFaceStencil = s;
    }
    return [device newDepthStencilStateWithDescriptor:d];
}

static id<MTLTexture> target(MTLPixelFormat format, NSUInteger w, NSUInteger h, NSUInteger samples) {
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:w height:h mipmapped:NO];
    d.storageMode = MTLStorageModePrivate;
    d.usage = MTLTextureUsageRenderTarget;
    if (samples > 1) {
        d.textureType = MTLTextureType2DMultisample;
        d.sampleCount = samples;
        if (format == MTLPixelFormatRGBA8Unorm) d.usage |= MTLTextureUsageShaderRead;   // describe()
    }
    return [device newTextureWithDescriptor:d];
}

static id<MTLRenderCommandEncoder> begin(id<MTLCommandBuffer> cb, id<MTLTexture> color, id<MTLTexture> resolved,
                                         id<MTLTexture> depth, bool load, bool store, double clear) {
    MTLRenderPassDescriptor *d = [MTLRenderPassDescriptor renderPassDescriptor];
    d.colorAttachments[0].texture = color;
    d.colorAttachments[0].loadAction = load ? MTLLoadActionLoad : MTLLoadActionClear;
    d.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 1, 1);
    d.colorAttachments[0].storeAction = MTLStoreActionStore;
    if (resolved) {
        d.colorAttachments[0].resolveTexture = resolved;
        d.colorAttachments[0].storeAction = MTLStoreActionStoreAndMultisampleResolve;
    }
    d.depthAttachment.texture = depth;
    d.depthAttachment.loadAction = load ? MTLLoadActionLoad : MTLLoadActionClear;
    d.depthAttachment.clearDepth = clear;
    d.depthAttachment.storeAction = store ? MTLStoreActionStore : MTLStoreActionDontCare;
    if (depth.pixelFormat == MTLPixelFormatDepth32Float_Stencil8) {
        d.stencilAttachment.texture = depth;
        d.stencilAttachment.loadAction = d.depthAttachment.loadAction;
        d.stencilAttachment.storeAction = MTLStoreActionStore;
    }
    return [cb renderCommandEncoderWithDescriptor:d];
}

// Pectin reports what it does not draw as an internal error, and faults of the GPU with other codes.
static bool refused(const char *name, id<MTLCommandBuffer> cb) {
    if (cb.status == MTLCommandBufferStatusCompleted) return false;
    const bool skip = cb.error.code == MTLCommandBufferErrorInternal;
    printf("%s  %s: %s\n", skip ? "SKIP" : "FAIL", name, cb.error.localizedDescription.UTF8String);
    skip ? skipped++ : failed++;
    return true;
}

enum { LISTED = 200 };
typedef struct { uint32_t x, y; uint8_t want[4], got[4]; } Wrong;

static NSString *color_name(const uint8_t c[4]) {
    static const struct { uint8_t c[4]; const char *name; } names[] = {
        { { 255, 0, 0, 255 }, "red" }, { { 0, 255, 0, 255 }, "green" }, { { 255, 255, 255, 255 }, "white" },
        { { 255, 255, 0, 255 }, "yellow" }, { { 255, 0, 255, 255 }, "purple" }, { { 0, 255, 255, 255 }, "cyan" },
        { { 0, 0, 255, 255 }, "blue" } };
    for (size_t i = 0; i < sizeof(names) / sizeof(*names); ++i) if (!memcmp(names[i].c, c, 4)) return @(names[i].name);
    return [NSString stringWithFormat:@"%02x%02x%02x%02x", c[0], c[1], c[2], c[3]];
}

// Prints how often each colour took the place of another, and lists the pixels with their samples in the file.
static void describe(const char *name, NSData *data, uint32_t total, NSCountedSet *kinds, id<MTLTexture> color) {
    for (NSString *kind in [kinds.allObjects sortedArrayUsingSelector:@selector(compare:)])
        printf("      %lu x %s\n", (unsigned long)[kinds countForObject:kind], kind.UTF8String);
    static FILE *file;
    if (!file) {
        NSString *path = [NSBundle.mainBundle.executablePath.stringByDeletingLastPathComponent
            stringByAppendingPathComponent:@"early_depth-pixels.txt"];
        file = fopen(path.fileSystemRepresentation, "w");
        if (!file) { printf("      cannot write %s\n", path.UTF8String); return; }
        printf("      pixels in %s\n", path.UTF8String);
    }
    const Wrong *wrong = data.bytes;
    const NSUInteger n = data.length / sizeof(Wrong);
    const float *sample = NULL;
    id<MTLBuffer> out;
    fprintf(file, "%s: %u wrong, %lu listed\n", name, total, (unsigned long)n);
    if (color.sampleCount > 1) {
        NSError *err = nil;
        id<MTLComputePipelineState> read = [device newComputePipelineStateWithFunction:[library newFunctionWithName:@"samples"]
                                                                                 error:&err];
        if (read) {
            id<MTLBuffer> at = [device newBufferWithLength:n * 8 options:MTLResourceStorageModeShared];
            out = [device newBufferWithLength:n * 64 options:MTLResourceStorageModeShared];
            for (NSUInteger i = 0; i < n; ++i) memcpy((uint32_t *)at.contents + i * 2, &wrong[i], 8);
            id<MTLCommandBuffer> cb = [queue commandBuffer];
            id<MTLComputeCommandEncoder> e = [cb computeCommandEncoder];
            [e setComputePipelineState:read];
            [e setTexture:color atIndex:0];
            [e setBuffer:at offset:0 atIndex:0];
            [e setBuffer:out offset:0 atIndex:1];
            [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
            [e endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            err = cb.error;
            if (cb.status == MTLCommandBufferStatusCompleted) sample = out.contents;
        }
        if (!sample) fprintf(file, "no samples: %s\n", err.localizedDescription.UTF8String);
    }
    for (NSUInteger i = 0; i < n; ++i) {
        fprintf(file, "%u,%u expected %s got %s", wrong[i].x, wrong[i].y, color_name(wrong[i].want).UTF8String,
                color_name(wrong[i].got).UTF8String);
        for (int k = 0; sample && k < 4; ++k) {
            uint8_t c[4];
            for (int j = 0; j < 4; ++j) c[j] = (uint8_t)(sample[i * 16 + (NSUInteger)(k * 4 + j)] * 255 + .5f);
            fprintf(file, "%s %s", k ? "" : " samples", color_name(c).UTF8String);
        }
        fputc('\n', file);
    }
    fflush(file);
}

// Every pass after the first loads the colour, depth and stencil that the one before stored.
static void check(NSString *name, uint32_t w, uint32_t h, MTLPixelFormat format, NSUInteger samples, enum way way,
                  const Pass *passes, int count) {
    @autoreleasepool {
        NSString *why = nil;
        for (int i = 0; i < count && !why; ++i)
            for (int k = 0; k < passes[i].count && !why; ++k) {
                const Draw *draw = &passes[i].draws[k];
                pipeline(draw->function ?: "paint", draw->dots, format, samples, &why);
                if (@available(macOS 26.0, *)) {} else if (draw->high) why = @"depth bounds need macOS 26";
            }
        id<MTLTexture> depth = target(format, w, h, samples), color = target(MTLPixelFormatRGBA8Unorm, w, h, samples);
        id<MTLTexture> resolved = samples > 1 ? target(MTLPixelFormatRGBA8Unorm, w, h, 1) : nil;
        if (!why && (!depth || !color || (samples > 1 && !resolved))) why = @"no texture";
        if (why) { printf("SKIP  %s: %s\n", name.UTF8String, why.UTF8String); skipped++; return; }

        id<MTLCommandBuffer> cb = [queue commandBuffer];
        id<MTLRenderCommandEncoder> e;
        id<MTLBuffer> dots;
        const uint32_t size[2] = { w, h };
        for (int i = 0; i < count; ++i) {
            if (!i || way == PASSES)
                e = begin(cb, color, resolved, depth, i > 0, way != BARRIER_NOT_STORED, passes[i].clear);
            else if ([device.name hasPrefix:@"Broadcom"])
                [e memoryBarrierWithScope:MTLBarrierScopeRenderTargets afterStages:MTLRenderStageFragment
                             beforeStages:MTLRenderStageFragment];
            for (int k = 0; k < passes[i].count; ++k) {
                const Draw *draw = &passes[i].draws[k];
                [e setRenderPipelineState:pipeline(draw->function ?: "paint", draw->dots, format, samples, &why)];
                [e setDepthStencilState:state(draw)];
                [e setStencilReferenceValue:draw->reference];
                [e setDepthBias:draw->bias slopeScale:0 clamp:0];
                if (@available(macOS 26.0, *))
                    [e setDepthTestMinBound:draw->high ? draw->low : 0 maxBound:draw->high ? draw->high : 1];
                [e setScissorRect:draw->rect.width ? draw->rect : (MTLScissorRect){ 0, 0, w, h }];
                if (passes[i].buffers) {
                    // buffers of their own, so that the draws do not fit one of the driver's jobs
                    id<MTLBuffer> b = [device newBufferWithLength:65536 options:MTLResourceStorageModeShared];
                    memcpy(b.contents, &draw->q, sizeof(Quad));
                    [e setVertexBuffer:b offset:0 atIndex:0];
                    [e setFragmentBuffer:b offset:0 atIndex:0];
                } else {
                    [e setVertexBytes:&draw->q length:sizeof(Quad) atIndex:0];
                    [e setFragmentBytes:&draw->q length:sizeof(Quad) atIndex:0];
                }
                [e setFragmentBytes:size length:sizeof(size) atIndex:1];
                if (draw->dots) {
                    if (!dots) {
                        NSMutableData *at = [NSMutableData new];
                        for (uint32_t y = 0; y < h; ++y)
                            for (uint32_t x = 0; x < w; ++x)
                                if (lone(x, y)) [at appendBytes:(uint32_t[2]){ x, y } length:8];
                        dots = [device newBufferWithBytes:at.bytes length:at.length options:MTLResourceStorageModeShared];
                    }
                    [e setVertexBytes:size length:sizeof(size) atIndex:1];
                    [e setVertexBuffer:dots offset:0 atIndex:2];
                    [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:dots.length / 8];
                } else {
                    [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
                }
            }
            if (i + 1 == count || way == PASSES) [e endEncoding];
        }
        const NSUInteger row = (w * 4 + 255) & ~255u;
        id<MTLBuffer> out = [device newBufferWithLength:row * h options:MTLResourceStorageModeShared];
        id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
        [blit copyFromTexture:resolved ?: color sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(w, h, 1) toBuffer:out destinationOffset:0 destinationBytesPerRow:row
          destinationBytesPerImage:row * h];
        [blit endEncoding];
        [cb commit];
        [cb waitUntilCompleted];
        if (refused(name.UTF8String, cb)) return;

        uint32_t wrong = 0, close = 0, first[2] = { 0, 0 };
        NSMutableData *list = [NSMutableData new];
        NSCountedSet *kinds = [NSCountedSet new];
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                double z = passes[0].clear;
                int stencil = 0;
                float want[4] = { 0, 0, 1, 1 };
                bool unclear = false;
                for (int i = 0; i < count; ++i)
                    for (int k = 0; k < passes[i].count; ++k) {
                        const Draw *draw = &passes[i].draws[k];
                        const MTLScissorRect r = draw->rect;
                        if (r.width && (x < r.x || y < r.y || x >= r.x + r.width || y >= r.y + r.height)) continue;
                        if (draw->dots && !lone(x, y)) continue;
                        const char *f = draw->function ?: "paint";
                        if (!strcmp(f, "cut") && ((x + y) & 1)) continue;
                        double d = draw->q.base + draw->q.dx * (x + .5) / w + draw->q.dy * (y + .5) / h;
                        const double slope = fabs(draw->q.dx) / w + fabs(draw->q.dy) / h;
                        if (draw->bias) d += draw->bias * (format == MTLPixelFormatDepth16Unorm ? 1. / 65536 : ldexp(1, -24));
                        if (!strcmp(f, "shape")) d = pattern(x, y, w, h, draw->q.pattern) ? .75 : .25;
                        if (draw->high && (z < draw->low || z > draw->high)) continue;
                        // where two slopes meet, rounding and the place of the samples decide
                        if (slope && fabs(d - z) < 2 * slope + 1e-4) unclear = true;
                        if (draw->stencil && !compare(draw->stencilCompare, draw->reference, stencil)) continue;
                        if (!compare(draw->compare, d, z)) {
                            if (draw->stencil && stencil < 255) stencil++;
                            continue;
                        }
                        if (!draw->keep) z = d;
                        memcpy(want, draw->q.color, sizeof(want));
                    }
                const uint8_t *got = (const uint8_t *)out.contents + y * row + x * 4;
                if (unclear) { close++; continue; }
                Wrong pixel = { .x = x, .y = y };
                for (int c = 0; c < 4; ++c) pixel.want[c] = (uint8_t)(want[c] * 255);
                memcpy(pixel.got, got, 4);
                if (!memcmp(pixel.want, pixel.got, 4)) continue;
                if (!wrong++) { first[0] = x; first[1] = y; }
                if (wrong <= LISTED) [list appendBytes:&pixel length:sizeof(pixel)];
                [kinds addObject:[NSString stringWithFormat:@"expected %@, got %@", color_name(pixel.want), color_name(got)]];
            }
        if (wrong) {
            printf("FAIL  %s: %u of %u pixels wrong, the first at %u,%u\n", name.UTF8String, wrong, w * h, first[0], first[1]);
            describe(name.UTF8String, list, wrong, kinds, color);
            failed++;
        } else if (close * 4 > w * h) {
            printf("FAIL  %s: %u of %u pixels too close to tell\n", name.UTF8String, close, w * h);
            failed++;
        } else {
            printf("PASS  %s\n", name.UTF8String);
            passed++;
        }
    }
}
#define CHECK(name, w, h, format, samples, ...) do { \
    const Pass passes_[] = { __VA_ARGS__ }; \
    check(name, w, h, format, samples, PASSES, passes_, sizeof(passes_) / sizeof(*passes_)); } while (0)

static const char *format_name(MTLPixelFormat f) {
    return f == MTLPixelFormatDepth16Unorm ? "16-bit" : f == MTLPixelFormatDepth32Float ? "32-bit" : "32-bit and stencil";
}

static void cleared(MTLPixelFormat f, NSUInteger samples) {
    NSString *(^name)(const char *) = ^(const char *what) {
        return [NSString stringWithFormat:@"%s, %s depth, %lu sample%s", what, format_name(f), (unsigned long)samples, samples > 1 ? "s" : ""];
    };
    const uint32_t w = 150, h = 90;
    const Quad near = { .25f, 0, 0, 0, RED }, far = { .75f, 0, 0, 0, GREEN }, middle = { .5f, 0, 0, 0, WHITE };
    CHECK(name("less, near then far"), w, h, f, samples, PASS(1, { near, .compare = LT }, { far, .compare = LT }));
    CHECK(name("less, far then near"), w, h, f, samples, PASS(1, { far, .compare = LT }, { near, .compare = LT }));
    CHECK(name("greater, near then far"), w, h, f, samples, PASS(0, { near, .compare = GT }, { far, .compare = GT }));
    CHECK(name("greater, far then near"), w, h, f, samples, PASS(0, { far, .compare = GT }, { near, .compare = GT }));
    CHECK(name("slopes that cross"), w, h, f, samples,
          PASS(1, { { .2f, .6f, 0, 0, RED }, .compare = LT }, { { .8f, -.6f, 0, 0, GREEN }, .compare = LT },
                  { { .3f, 0, .5f, 0, YELLOW }, .compare = LE }));
    CHECK(name("less, then greater, then less"), w, h, f, samples,
          PASS(1, { near, .compare = LT }, { far, .compare = GT }, { middle, .compare = LT }, { { .6f, 0, 0, 0, YELLOW }, .compare = LT }));
    CHECK(name("greater, then less, then greater"), w, h, f, samples,
          PASS(0, { far, .compare = GT }, { near, .compare = LT }, { middle, .compare = GT }, { { .4f, 0, 0, 0, YELLOW }, .compare = GT }));
    CHECK(name("always moves depth away, then less"), w, h, f, samples,
          PASS(1, { near, .compare = LT }, { far, .compare = ALL }, { middle, .compare = LT }));
    CHECK(name("not equal moves depth away, then less"), w, h, f, samples,
          PASS(1, { near, .compare = LT }, { far, .compare = NE }, { middle, .compare = LT }));
    CHECK(name("equal"), w, h, f, samples,
          PASS(1, { near, .compare = LT }, { { .25f, 0, 0, 0, YELLOW }, .compare = EQ }, { far, .compare = EQ }));
    CHECK(name("equal and never only"), w, h, f, samples,
          PASS(0, { { 0, 0, 0, 0, WHITE }, .compare = EQ, .rect = { 3, 5, 90, 60 } }, { near, .compare = NONE }));
    CHECK(name("depth test without depth writes"), w, h, f, samples,
          PASS(1, { near, .compare = LT, .keep = true }, { far, .compare = LT }, { middle, .compare = GT }));
    CHECK(name("discard, then behind it"), w, h, f, samples, PASS(1, { near, "cut", .compare = LT }, { far, .compare = LT }));
    CHECK(name("discard behind something"), w, h, f, samples,
          PASS(1, { near, .compare = LT, .rect = { 0, 0, 70, 90 } }, { middle, "cut", .compare = LT }, { far, .compare = LT }));
    CHECK(name("depth from the shader, then less"), w, h, f, samples,
          PASS(1, { near, "shape", .compare = LT }, { middle, .compare = LT }, { far, .compare = LT }));
    CHECK(name("depth from the shader, then greater"), w, h, f, samples,
          PASS(0, { near, "shape", .compare = GT }, { middle, .compare = GT }, { far, .compare = GT }));
    CHECK(name("depth from the shader between ordinary draws"), w, h, f, samples,
          PASS(1, { middle, .compare = LT }, { far, "shape", .compare = ALL }, { { .6f, 0, 0, 0, YELLOW }, .compare = LT }));
    CHECK(name("depth bias forward and back"), w, h, f, samples,
          PASS(1, { middle, .compare = LT }, { { .5f, 0, 0, 0, YELLOW }, .compare = LT, .bias = -64, .rect = { 0, 0, 75, 90 } },
                  { { .5f, 0, 0, 0, PURPLE }, .compare = LT, .bias = 64, .rect = { 70, 0, 80, 90 } }));
    CHECK(name("depth bounds"), w, h, f, samples,
          PASS(1, { near, "shape", .compare = LT }, { { .1f, 0, 0, 0, YELLOW }, .compare = LT, .low = .5f, .high = .9f },
                  { { .2f, 0, 0, 0, PURPLE }, .compare = LT }));
    if (f == MTLPixelFormatDepth32Float_Stencil8)
        CHECK(name("stencil counts what depth hides"), w, h, f, samples,
              PASS(1, { near, .compare = LT, .rect = { 20, 10, 101, 70 } }, { far, .compare = LT, .stencil = true, .stencilCompare = ALL },
                      { far, .compare = LT, .stencil = true, .stencilCompare = ALL, .rect = { 40, 0, 60, 90 } },
                      { { .1f, 0, 0, 0, YELLOW }, .compare = ALL, .stencil = true, .stencilCompare = EQ, .reference = 2 },
                      { { .1f, 0, 0, 0, PURPLE }, .compare = ALL, .stencil = true, .stencilCompare = EQ, .reference = 1 }));
}

// Depth from memory: every pixel has its own neighbours, also in the last row and column.
static void loaded(MTLPixelFormat f, NSUInteger samples, uint32_t w, uint32_t h) {
    NSString *(^name)(const char *) = ^(const char *what) {
        return [NSString stringWithFormat:@"loaded %ux%u, %s, %s depth, %lu sample%s", w, h, what, format_name(f),
                (unsigned long)samples, samples > 1 ? "s" : ""];
    };
    const Draw shape = { { 0, 0, 0, 1, RED }, "shape", .compare = ALL };
    const Quad middle = { .5f, 0, 0, 0, WHITE };
    // the last column and the last row on their own
    const MTLScissorRect right = { w - 1, 0, 1, h }, bottom = { 0, h - 1, w, 1 };
    CHECK(name("less"), w, h, f, samples, PASS(1, shape),
          PASS(1, { middle, .compare = LT }, { { .6f, 0, 0, 0, GREEN }, .compare = LT },
                  { { .4f, 0, 0, 0, YELLOW }, .compare = LT, .rect = right }, { { .2f, 0, 0, 0, PURPLE }, .compare = LT, .rect = bottom }),
          PASS(1, { { .45f, 0, 0, 0, GREEN }, .compare = GT, .keep = true }));
    CHECK(name("greater"), w, h, f, samples, PASS(1, shape),
          PASS(1, { middle, .compare = GT }, { { .4f, 0, 0, 0, GREEN }, .compare = GT },
                  { { .6f, 0, 0, 0, YELLOW }, .compare = GT, .rect = right }, { { .8f, 0, 0, 0, PURPLE }, .compare = GT, .rect = bottom }),
          PASS(1, { { .55f, 0, 0, 0, GREEN }, .compare = LT, .keep = true }));
    CHECK(name("both directions"), w, h, f, samples, PASS(1, shape),
          PASS(1, { middle, .compare = LT }, { { .6f, 0, 0, 0, GREEN }, .compare = GT }, { { .55f, 0, 0, 0, YELLOW }, .compare = LT }),
          PASS(1, { { .52f, 0, 0, 0, PURPLE }, .compare = GT }, { { .1f, 0, 0, 0, RED }, .compare = GT }));
    // depth from ordinary draws, which the early depth test may have handled already
    CHECK(name("ordinary draws, less"), w, h, f, samples,
          PASS(1, { { .75f, 0, 0, 0, RED }, .compare = LT }, { { .25f, 0, 0, 0, GREEN }, .compare = LT, .rect = { w / 3, h / 4, w - w / 3, h / 2 } }),
          PASS(1, { middle, .compare = LT }, { { .6f, 0, 0, 0, YELLOW }, .compare = LT }));
    CHECK(name("ordinary draws, greater"), w, h, f, samples,
          PASS(0, { { .25f, 0, 0, 0, RED }, .compare = GT }, { { .75f, 0, 0, 0, GREEN }, .compare = GT, .rect = { w / 3, h / 4, w - w / 3, h / 2 } }),
          PASS(0, { middle, .compare = GT }, { { .4f, 0, 0, 0, YELLOW }, .compare = GT }));
}

// More buffers than one of the driver's jobs can hold: the rest of the pass loads the depth so far.
static void split(MTLPixelFormat f, uint32_t w, uint32_t h, bool less) {
    enum { COUNT = 200 };
    static Draw draws[COUNT];
    const float colors[][4] = { RED, GREEN, WHITE, YELLOW, PURPLE };
    for (uint32_t i = 0; i < COUNT; ++i) {
        const uint32_t x = i * 37 % w, y = i * 53 % h;
        const float z = (float)(1 + i * 71 % 199) / 200;
        draws[i] = (Draw){ { z, 0, 0, 0, { 0 } }, .compare = less ? LT : GT,
                           .rect = { x, y, MIN(w - x, 40 + i % 50), MIN(h - y, 30 + i % 40) } };
        memcpy(draws[i].q.color, colors[i % 5], sizeof(colors[0]));
    }
    const Pass pass = { draws, COUNT, less ? 1 : 0, true };
    check([NSString stringWithFormat:@"200 draws with their own buffers, %ux%u, %s, %s depth", w, h, less ? "less" : "greater",
           format_name(f)], w, h, f, 1, PASSES, &pass, 1);
}

// The scenes "less" and "greater" of loaded() in one pass with barriers
static void barriers(NSUInteger samples, uint32_t w, uint32_t h, enum way way) {
    const MTLPixelFormat f = MTLPixelFormatDepth32Float;
    NSString *(^name)(const char *) = ^(const char *what) {
        return [NSString stringWithFormat:@"one pass with barriers %ux%u, %s, %s depth, %s, %lu sample%s", w, h, what,
                format_name(f), way == BARRIER_STORED ? "stored" : "not stored", (unsigned long)samples, samples > 1 ? "s" : ""];
    };
    const Draw shape = { { 0, 0, 0, 1, RED }, "shape", .compare = ALL };
    const Quad middle = { .5f, 0, 0, 0, WHITE };
    const MTLScissorRect right = { w - 1, 0, 1, h }, bottom = { 0, h - 1, w, 1 };
    const Pass less[] = {
        PASS(1, shape),
        PASS(1, { middle, .compare = LT }, { { .6f, 0, 0, 0, CYAN }, .compare = LT },
                { { .4f, 0, 0, 0, YELLOW }, .compare = LT, .rect = right }, { { .2f, 0, 0, 0, PURPLE }, .compare = LT, .rect = bottom }),
        PASS(1, { { .45f, 0, 0, 0, GREEN }, .compare = GT, .keep = true }) };
    const Pass greater[] = {
        PASS(1, shape),
        PASS(1, { middle, .compare = GT }, { { .4f, 0, 0, 0, CYAN }, .compare = GT },
                { { .6f, 0, 0, 0, YELLOW }, .compare = GT, .rect = right }, { { .8f, 0, 0, 0, PURPLE }, .compare = GT, .rect = bottom }),
        PASS(1, { { .55f, 0, 0, 0, GREEN }, .compare = LT, .keep = true }) };
    check(name("less"), w, h, f, samples, way, less, 3);
    check(name("greater"), w, h, f, samples, way, greater, 3);
}

// Lone pixels from ordinary draws only: no shader writes depth.
static void lone_pixels(NSUInteger samples, uint32_t w, uint32_t h) {
    const MTLPixelFormat f = MTLPixelFormatDepth32Float;
    NSString *(^name)(const char *) = ^(const char *what) {
        return [NSString stringWithFormat:@"loaded %ux%u, lone pixels from ordinary draws, %s, %s depth, %lu sample%s", w, h, what,
                format_name(f), (unsigned long)samples, samples > 1 ? "s" : ""];
    };
    const Quad near = { .25f, 0, 0, 0, RED }, far = { .75f, 0, 0, 0, RED }, middle = { .5f, 0, 0, 0, WHITE };
    const Draw far_dots = { { .75f, 0, 0, 0, PURPLE }, .compare = GT, .dots = true };
    const Draw near_dots = { { .25f, 0, 0, 0, PURPLE }, .compare = LT, .dots = true };
    CHECK(name("far ones, less"), w, h, f, samples, PASS(0, { near, .compare = GT }, far_dots),
          PASS(0, { middle, .compare = LT }, { { .6f, 0, 0, 0, CYAN }, .compare = LT }),
          PASS(0, { { .45f, 0, 0, 0, GREEN }, .compare = GT, .keep = true }));
    CHECK(name("far ones, greater then less"), w, h, f, samples, PASS(0, { near, .compare = GT }, far_dots),
          PASS(0, { middle, .compare = GT }, { { .4f, 0, 0, 0, CYAN }, .compare = GT }),
          PASS(0, { { .55f, 0, 0, 0, GREEN }, .compare = LT, .keep = true }));
    CHECK(name("near ones, greater"), w, h, f, samples, PASS(1, { far, .compare = LT }, near_dots),
          PASS(1, { middle, .compare = GT }, { { .4f, 0, 0, 0, CYAN }, .compare = GT }),
          PASS(1, { { .55f, 0, 0, 0, GREEN }, .compare = LT, .keep = true }));
}

static int by_value(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static void timing(const char *name, int count, bool front, bool load) {
    enum { W = 1920, H = 1080, RUNS = 10 };
    const MTLPixelFormat format = MTLPixelFormatDepth32Float;
    double ms[RUNS];
    id<MTLTexture> color = target(MTLPixelFormatRGBA8Unorm, W, H, 1), depth = target(format, W, H, 1);
    NSString *why = nil;
    id<MTLRenderPipelineState> costly = pipeline("costly", false, format, 1, &why), paint = pipeline("paint", false, format, 1, &why);
    if (!costly || !paint) { printf("SKIP  %s: %s\n", name, why.UTF8String); skipped++; return; }
    const Draw how = { .compare = LE };
    id<MTLDepthStencilState> depth_test = state(&how);
    for (int run = -1; run < RUNS; ++run) {   // the first one compiles
        @autoreleasepool {
            if (load) {
                // the depth of the nearest quad, as from a depth pass
                const Quad q = { .1f, 0, 0, 0, RED };
                id<MTLCommandBuffer> before = [queue commandBuffer];
                id<MTLRenderCommandEncoder> e = begin(before, color, nil, depth, false, true, 1);
                [e setRenderPipelineState:paint];
                [e setDepthStencilState:depth_test];
                [e setVertexBytes:&q length:sizeof(q) atIndex:0];
                [e setFragmentBytes:&q length:sizeof(q) atIndex:0];
                [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
                [e endEncoding];
                [before commit];
                [before waitUntilCompleted];
            }
            id<MTLCommandBuffer> cb = [queue commandBuffer];
            id<MTLRenderCommandEncoder> e = begin(cb, color, nil, depth, load, true, 1);
            [e setRenderPipelineState:costly];
            [e setDepthStencilState:depth_test];
            for (int i = 0; i < count; ++i) {
                const int place = front ? i : count - 1 - i;
                const Quad q = { .1f + .025f * (float)place, 0, 0, 0, { (float)place / 32, .3f, .6f, 1 } };
                [e setVertexBytes:&q length:sizeof(q) atIndex:0];
                [e setFragmentBytes:&q length:sizeof(q) atIndex:0];
                [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
            }
            [e endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            if (refused(name, cb)) return;
            if (run >= 0) ms[run] = (cb.GPUEndTime - cb.GPUStartTime) * 1000;
        }
    }
    qsort(ms, RUNS, sizeof(*ms), by_value);
    printf("TIME  %-58s %8.3f ms (%.3f to %.3f)\n", name, (ms[RUNS / 2 - 1] + ms[RUNS / 2]) / 2, ms[0], ms[RUNS - 1]);
}

int main(void) {
    @autoreleasepool {
        setvbuf(stdout, NULL, _IOLBF, 0);
        device = MTLCreateSystemDefaultDevice();
        queue = [device newCommandQueue];
        NSError *err = nil;
        library = [device newLibraryWithSource:source options:nil error:&err];
        if (!library) { NSLog(@"%@", err); return 1; }
        printf("%s, %s\n", device.name.UTF8String, NSProcessInfo.processInfo.operatingSystemVersionString.UTF8String);

        const MTLPixelFormat formats[] = { MTLPixelFormatDepth32Float, MTLPixelFormatDepth16Unorm, MTLPixelFormatDepth32Float_Stencil8 };
        const uint32_t sizes[][2] = { { 64, 64 }, { 128, 192 }, { 65, 64 }, { 64, 65 }, { 100, 70 }, { 130, 66 }, { 131, 97 },
                                      { 2, 2 }, { 322, 182 } };
        for (int f = 0; f < 3; ++f)
            for (NSUInteger samples = 1; samples <= 4; samples += 3) {
                cleared(formats[f], samples);
                for (size_t s = 0; s < sizeof(sizes) / sizeof(*sizes); ++s) loaded(formats[f], samples, sizes[s][0], sizes[s][1]);
            }
        loaded(MTLPixelFormatDepth32Float, 1, 1920, 1080);
        for (int f = 0; f < 3; ++f)
            for (int less = 0; less < 2; ++less) {
                split(formats[f], 200, 150, less);
                split(formats[f], 201, 150, less);
            }

        const uint32_t even[][2] = { { 64, 64 }, { 128, 192 }, { 100, 70 }, { 130, 66 }, { 322, 182 }, { 1920, 1080 } };
        for (size_t s = 0; s < sizeof(even) / sizeof(*even); ++s)
            for (NSUInteger samples = 1; samples <= 4; samples += 3) {
                barriers(samples, even[s][0], even[s][1], BARRIER_STORED);
                barriers(samples, even[s][0], even[s][1], BARRIER_NOT_STORED);
                lone_pixels(samples, even[s][0], even[s][1]);
            }

        printf("1920x1080, median of 10:\n");
        timing("one quad, depth cleared", 1, true, false);
        timing("32 quads front to back, depth cleared", 32, true, false);
        timing("32 quads back to front, depth cleared", 32, false, false);
        timing("one quad, depth loaded from an earlier pass", 1, true, true);
        timing("32 quads front to back, depth loaded from an earlier pass", 32, true, true);
        timing("32 quads back to front, depth loaded from an earlier pass", 32, false, true);
        printf("%d passed, %d failed, %d skipped\n", passed, failed, skipped);
        return failed ? 1 : skipped ? 2 : 0;
    }
}
