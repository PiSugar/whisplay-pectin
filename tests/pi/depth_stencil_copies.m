// Copies of Depth32Float_Stencil8 textures: buffers, regions, mip levels, slices, 4x and stencil views, checked with what
// shaders read. Passes on Apple silicon, with Metal validation too. No screen required.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
static NSString *source =
    @"#include <metal_stdlib>\nusing namespace metal;\n"
     "vertex float4 cover(uint i [[vertex_id]], constant float &z [[buffer(0)]]) {"
     " return float4(i == 1 ? 3.f : -1.f, i == 2 ? 3.f : -1.f, z, 1.f); }\n"
     "fragment float4 white() { return float4(1.f); }\n"
     "kernel void readBoth(depth2d<float, access::read> z [[texture(0)]], texture2d<uint, access::read> s [[texture(1)]],"
     " device float *depth [[buffer(0)]], device uint *stencil [[buffer(1)]], uint2 p [[thread_position_in_grid]]) {"
     " uint i = p.y * z.get_width() + p.x; depth[i] = z.read(p); stencil[i] = s.read(p).x; }\n";
enum { DepthOnly = MTLBlitOptionDepthFromDepthStencil, StencilOnly = MTLBlitOptionStencilFromDepthStencil, Cell = 16 };
static const MTLPixelFormat Both = MTLPixelFormatDepth32Float_Stencil8;
static id<MTLDevice> device;
static id<MTLCommandQueue> queue;
static id<MTLLibrary> library;
static id<MTLComputePipelineState> reader;
static unsigned checks, failures;

typedef struct { NSUInteger w, h; NSMutableData *z, *s; } Image;   // tight rows of depth and of stencil
static float *depth(Image m) { return m.z.mutableBytes; }
static uint8_t *stencil(Image m) { return m.s.mutableBytes; }
static Image image(NSUInteger w, NSUInteger h, unsigned seed) {
    Image m = { w, h, [NSMutableData dataWithLength:w * h * 4], [NSMutableData dataWithLength:w * h] };
    for (NSUInteger i = 0; i < w * h; ++i) {
        depth(m)[i] = (float)((i * 37 + seed * 101) % 65521) / 65536;
        stencil(m)[i] = (uint8_t)(i % w * 7 + i / w * 13 + seed * 31 + 1);
    }
    return m;
}
static void expect(Image got, Image want, const char *what) {
    ++checks;
    for (NSUInteger i = 0; i < want.w * want.h; ++i)
        if (depth(got)[i] != depth(want)[i] || stencil(got)[i] != stencil(want)[i]) {
            ++failures;
            printf("FAIL %lux%lu %s: (%lu,%lu) is %g/%02x, not %g/%02x\n", (unsigned long)want.w, (unsigned long)want.h, what,
                   (unsigned long)(i % want.w), (unsigned long)(i / want.w), depth(got)[i], stencil(got)[i], depth(want)[i],
                   stencil(want)[i]);
            return;
        }
}
static void finish(id<MTLCommandBuffer> cb) {
    [cb commit];
    [cb waitUntilCompleted];
    if (cb.error) { ++failures; printf("FAIL %s\n", cb.error.localizedDescription.UTF8String); }
}
static void blit(void (^encode)(id<MTLBlitCommandEncoder>)) {
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    id<MTLBlitCommandEncoder> e = [cb blitCommandEncoder];
    encode(e);
    [e endEncoding];
    finish(cb);
}
static id<MTLTexture> texture(NSUInteger w, NSUInteger h, NSUInteger levels, NSUInteger slices, NSUInteger samples) {
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:Both width:w height:h mipmapped:NO];
    d.textureType = samples > 1 ? MTLTextureType2DMultisample : slices > 1 ? MTLTextureType2DArray : MTLTextureType2D;
    d.sampleCount = samples;
    d.arrayLength = slices;
    d.mipmapLevelCount = levels;
    d.storageMode = MTLStorageModeShared;
    d.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget | MTLTextureUsagePixelFormatView;
    return [device newTextureWithDescriptor:d];
}
static id<MTLTexture> view(id<MTLTexture> t, MTLPixelFormat format, NSUInteger level, NSUInteger slice) {
    return [t newTextureViewWithPixelFormat:format textureType:MTLTextureType2D levels:NSMakeRange(level, 1) slices:NSMakeRange(slice, 1)];
}
// What a shader reads
static Image shader(id<MTLTexture> t, NSUInteger level, NSUInteger slice) {
    id<MTLTexture> z = view(t, Both, level, slice), s = view(t, MTLPixelFormatX32_Stencil8, level, slice);
    Image m = image(z.width, z.height, 0);
    id<MTLBuffer> a = [device newBufferWithLength:m.w * m.h * 4 options:0], b = [device newBufferWithLength:m.w * m.h * 4 options:0];
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    id<MTLComputeCommandEncoder> e = [cb computeCommandEncoder];
    [e setComputePipelineState:reader];
    [e setTexture:z atIndex:0];
    [e setTexture:s atIndex:1];
    [e setBuffer:a offset:0 atIndex:0];
    [e setBuffer:b offset:0 atIndex:1];
    [e dispatchThreads:MTLSizeMake(m.w, m.h, 1) threadsPerThreadgroup:MTLSizeMake(8, 1, 1)];
    [e endEncoding];
    finish(cb);
    memcpy(depth(m), a.contents, a.length);
    for (NSUInteger i = 0; i < m.w * m.h; ++i) stencil(m)[i] = (uint8_t)((uint32_t *)b.contents)[i];
    return m;
}
// The depth or the stencil of m into the texture at o, from rows with a gap after them
static void upload(id<MTLTexture> t, NSUInteger level, NSUInteger slice, MTLOrigin o, Image m, MTLBlitOption part) {
    const NSUInteger unit = part == StencilOnly ? 1 : 4, pitch = (m.w + 3) * unit, start = 5 * unit;
    id<MTLBuffer> b = [device newBufferWithLength:start + pitch * m.h options:0];
    memset(b.contents, 0xee, b.length);
    for (NSUInteger y = 0; y < m.h; ++y)
        memcpy((uint8_t *)b.contents + start + y * pitch, (uint8_t *)(unit == 1 ? m.s : m.z).bytes + y * m.w * unit, m.w * unit);
    blit(^(id<MTLBlitCommandEncoder> e) {
        [e copyFromBuffer:b sourceOffset:start sourceBytesPerRow:pitch sourceBytesPerImage:pitch * m.h
               sourceSize:MTLSizeMake(m.w, m.h, 1) toTexture:t destinationSlice:slice destinationLevel:level
        destinationOrigin:o options:part]; });
}
// A region of the texture through buffers. The gaps after the rows must stay as they are.
static Image download(id<MTLTexture> t, NSUInteger level, NSUInteger slice, MTLOrigin o, NSUInteger w, NSUInteger h, BOOL stencilView) {
    Image m = image(w, h, 0);
    for (int i = 0; i < 2; ++i) {
        const NSUInteger unit = i ? 1 : 4, pitch = (w + 3) * unit, start = 5 * unit;
        id<MTLBuffer> b = [device newBufferWithLength:start + pitch * h options:0];
        memset(b.contents, 0xee, b.length);
        const BOOL viewed = i && stencilView;
        id<MTLTexture> from = viewed ? view(t, MTLPixelFormatX32_Stencil8, level, slice) : t;
        blit(^(id<MTLBlitCommandEncoder> e) {
            [e copyFromTexture:from sourceSlice:viewed ? 0 : slice sourceLevel:viewed ? 0 : level sourceOrigin:o
                    sourceSize:MTLSizeMake(w, h, 1) toBuffer:b destinationOffset:start destinationBytesPerRow:pitch
      destinationBytesPerImage:pitch * h options:viewed ? MTLBlitOptionNone : i ? StencilOnly : DepthOnly]; });
        const uint8_t *p = b.contents;
        BOOL clean = YES;
        for (NSUInteger k = 0; k < start; ++k) clean &= p[k] == 0xee;
        for (NSUInteger y = 0; y < h; ++y) {
            const uint8_t *r = p + start + y * pitch;
            memcpy((uint8_t *)(i ? m.s : m.z).mutableBytes + y * w * unit, r, w * unit);
            for (NSUInteger k = w * unit; k < pitch; ++k) clean &= r[k] == 0xee;
        }
        ++checks;
        if (!clean) { ++failures; printf("FAIL %lux%lu: bytes outside the rows written\n", (unsigned long)w, (unsigned long)h); }
    }
    return m;
}
static Image crop(Image m, MTLOrigin o, NSUInteger w, NSUInteger h) {
    Image r = image(w, h, 0);
    for (NSUInteger y = 0; y < h; ++y) {
        memcpy(depth(r) + y * w, depth(m) + (o.y + y) * m.w + o.x, w * 4);
        memcpy(stencil(r) + y * w, stencil(m) + (o.y + y) * m.w + o.x, w);
    }
    return r;
}
static void paste(Image m, Image part, MTLOrigin o, BOOL z, BOOL s) {
    for (NSUInteger y = 0; y < part.h; ++y) {
        if (z) memcpy(depth(m) + (o.y + y) * m.w + o.x, depth(part) + y * part.w, part.w * 4);
        if (s) memcpy(stencil(m) + (o.y + y) * m.w + o.x, stencil(part) + y * part.w, part.w);
    }
}
static id<MTLRenderPipelineState> pipeline(NSUInteger samples, BOOL color) {
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = [library newFunctionWithName:@"cover"];
    d.fragmentFunction = color ? [library newFunctionWithName:@"white"] : nil;
    d.rasterSampleCount = samples;
    if (color) d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
    d.depthAttachmentPixelFormat = d.stencilAttachmentPixelFormat = Both;
    NSError *error = nil;
    id<MTLRenderPipelineState> p = [device newRenderPipelineStateWithDescriptor:d error:&error];
    if (!p) { printf("%s\n", error.description.UTF8String); exit(1); }
    return p;
}
// Cells of their own depth and stencil. Without a color target they are drawn, with one they are compared with it:
// white where both are equal.
static void cells(id<MTLTexture> t, id<MTLTexture> color, id<MTLTexture> resolved) {
    MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.depthAttachment.texture = pass.stencilAttachment.texture = t;
    pass.depthAttachment.loadAction = pass.stencilAttachment.loadAction = color ? MTLLoadActionLoad : MTLLoadActionClear;
    pass.depthAttachment.storeAction = pass.stencilAttachment.storeAction = MTLStoreActionStore;
    if (color) {
        pass.colorAttachments[0].texture = color;
        pass.colorAttachments[0].resolveTexture = resolved;
        pass.colorAttachments[0].loadAction = MTLLoadActionClear;
        pass.colorAttachments[0].storeAction = resolved ? MTLStoreActionMultisampleResolve : MTLStoreActionStore;
    }
    MTLStencilDescriptor *face = [MTLStencilDescriptor new];
    face.stencilCompareFunction = color ? MTLCompareFunctionEqual : MTLCompareFunctionAlways;
    face.depthStencilPassOperation = color ? MTLStencilOperationKeep : MTLStencilOperationReplace;
    MTLDepthStencilDescriptor *d = [MTLDepthStencilDescriptor new];
    d.depthCompareFunction = color ? MTLCompareFunctionEqual : MTLCompareFunctionAlways;
    d.depthWriteEnabled = !color;
    d.frontFaceStencil = d.backFaceStencil = face;
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    id<MTLRenderCommandEncoder> e = [cb renderCommandEncoderWithDescriptor:pass];
    [e setRenderPipelineState:pipeline(t.sampleCount, color != nil)];
    [e setDepthStencilState:[device newDepthStencilStateWithDescriptor:d]];
    for (NSUInteger y = 0, i = 1; y < t.height; y += Cell)
        for (NSUInteger x = 0; x < t.width; x += Cell, ++i) {
            const float z = (float)(i % 200) / 256;
            [e setScissorRect:(MTLScissorRect){ x, y, MIN(Cell, t.width - x), MIN(Cell, t.height - y) }];
            [e setStencilReferenceValue:(uint32_t)(i % 251)];
            [e setVertexBytes:&z length:sizeof(z) atIndex:0];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        }
    [e endEncoding];
    finish(cb);
}
static void copy_all(id<MTLTexture> from, id<MTLTexture> to) {
    blit(^(id<MTLBlitCommandEncoder> e) { [e copyFromTexture:from toTexture:to]; });
}
static void single(NSUInteger w, NSUInteger h) {
    const MTLOrigin o = MTLOriginMake(0, 0, 0), at = MTLOriginMake(w / 3, h / 3, 0), to = MTLOriginMake(w / 4, h / 2, 0);
    const NSUInteger pw = w / 2, ph = h / 2;
    id<MTLTexture> t = texture(w, h, 1, 1, 1), u = texture(w, h, 1, 1, 1);
    Image want = image(w, h, 1), part = image(pw, ph, 2);
    upload(t, 0, 0, o, want, DepthOnly);
    upload(t, 0, 0, o, want, StencilOnly);
    expect(shader(t, 0, 0), want, "from buffers");
    expect(download(t, 0, 0, o, w, h, NO), want, "to buffers");
    expect(download(t, 0, 0, at, pw, ph, YES), crop(want, at, pw, ph), "region to buffers, stencil view");
    upload(t, 0, 0, at, part, DepthOnly);
    paste(want, part, at, YES, NO);
    expect(shader(t, 0, 0), want, "a region of depth keeps the stencil");
    upload(t, 0, 0, to, part, StencilOnly);
    paste(want, part, to, NO, YES);
    expect(shader(t, 0, 0), want, "a region of stencil keeps the depth");
    copy_all(t, u);
    expect(shader(u, 0, 0), want, "to a texture");
    Image other = image(w, h, 3);
    upload(u, 0, 0, o, other, DepthOnly);
    upload(u, 0, 0, o, other, StencilOnly);
    blit(^(id<MTLBlitCommandEncoder> e) {
        [e copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:at sourceSize:MTLSizeMake(pw, ph, 1)
                 toTexture:u destinationSlice:0 destinationLevel:0 destinationOrigin:to]; });
    paste(other, crop(want, at, pw, ph), to, YES, YES);
    expect(shader(u, 0, 0), other, "a region to a texture");
    // The full height: the stencil follows the last row of depth.
    blit(^(id<MTLBlitCommandEncoder> e) {
        [e copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:o sourceSize:MTLSizeMake(pw, h, 1)
                 toTexture:u destinationSlice:0 destinationLevel:0 destinationOrigin:o]; });
    paste(other, crop(want, o, pw, h), o, YES, YES);
    expect(shader(u, 0, 0), other, "the left half to a texture");
    for (int i = 0; i < 2; ++i) {   // between a texture and the stencil view of another
        Image next = image(w, h, 4 + (unsigned)i);
        upload(t, 0, 0, o, next, DepthOnly);
        upload(t, 0, 0, o, next, StencilOnly);
        copy_all(i ? view(t, MTLPixelFormatX32_Stencil8, 0, 0) : t, i ? u : view(u, MTLPixelFormatX32_Stencil8, 0, 0));
        paste(other, next, o, NO, YES);
        expect(shader(u, 0, 0), other, i ? "a stencil view to a texture" : "a texture to a stencil view");
    }
    // The CPU reads a stencil view. Metal has no CPU access to the texture itself.
    Image cpu = shader(u, 0, 0);
    memset(stencil(cpu), 0, w * h);
    [view(u, MTLPixelFormatX32_Stencil8, 0, 0) getBytes:stencil(cpu) bytesPerRow:w fromRegion:MTLRegionMake2D(0, 0, w, h) mipmapLevel:0];
    expect(cpu, other, "getBytes of the stencil view");
    cells(t, nil, nil);
    Image drawn = shader(t, 0, 0);
    ++checks;
    if (stencil(drawn)[0] != 1) { ++failures; printf("FAIL %lux%lu: nothing drawn\n", (unsigned long)w, (unsigned long)h); }
    expect(download(t, 0, 0, o, w, h, NO), drawn, "drawn, to buffers");
    copy_all(t, u);
    expect(shader(u, 0, 0), drawn, "drawn, to a texture");
}
static void images(void) {
    enum { W = 100, H = 70, Levels = 3, Slices = 2 };
    id<MTLTexture> t = texture(W, H, Levels, Slices, 1), u = texture(W, H, Levels, Slices, 1);
    for (int pass = 0; pass < 2; ++pass)
        for (NSUInteger l = 0; l < Levels; ++l)
            for (NSUInteger s = 0; s < Slices; ++s) {
                Image m = image(W >> l, H >> l, (unsigned)(l * Slices + s + 1));
                if (!pass) {
                    upload(t, l, s, MTLOriginMake(0, 0, 0), m, DepthOnly);
                    upload(t, l, s, MTLOriginMake(0, 0, 0), m, StencilOnly);
                } else {
                    expect(shader(t, l, s), m, "level and slice from buffers");
                    expect(download(t, l, s, MTLOriginMake(0, 0, 0), m.w, m.h, YES), m, "level and slice to buffers");
                }
            }
    copy_all(t, u);
    for (NSUInteger l = 0; l < Levels; ++l)
        for (NSUInteger s = 0; s < Slices; ++s)
            expect(shader(u, l, s), image(W >> l, H >> l, (unsigned)(l * Slices + s + 1)), "level and slice to a texture");
}
static void multisample(NSUInteger w, NSUInteger h) {
    id<MTLTexture> t = texture(w, h, 1, 1, 4), u = texture(w, h, 1, 1, 4);
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:w height:h mipmapped:NO];
    d.usage = MTLTextureUsageRenderTarget;
    id<MTLTexture> resolved = [device newTextureWithDescriptor:d];
    d.textureType = MTLTextureType2DMultisample;
    d.sampleCount = 4;
    d.storageMode = MTLStorageModePrivate;
    id<MTLTexture> color = [device newTextureWithDescriptor:d];
    cells(t, nil, nil);
    copy_all(t, u);
    cells(u, color, resolved);
    NSMutableData *p = [NSMutableData dataWithLength:w * h * 4];
    [resolved getBytes:p.mutableBytes bytesPerRow:w * 4 fromRegion:MTLRegionMake2D(0, 0, w, h) mipmapLevel:0];
    NSUInteger wrong = 0;
    for (NSUInteger i = 0; i < w * h; ++i) wrong += ((uint32_t *)p.bytes)[i] != 0xffffffff;
    ++checks;
    if (wrong) { ++failures; printf("FAIL %lux%lu 4x: %lu pixels differ\n", (unsigned long)w, (unsigned long)h, (unsigned long)wrong); }
}
int main(void) { @autoreleasepool {
    setbuf(stdout, NULL);
    device = MTLCreateSystemDefaultDevice();
    queue = [device newCommandQueue];
    NSError *error = nil;
    library = [device newLibraryWithSource:source options:nil error:&error];
    reader = library ? [device newComputePipelineStateWithFunction:[library newFunctionWithName:@"readBoth"] error:&error] : nil;
    if (!queue || !reader) { printf("%s\n", error.description.UTF8String); return 1; }
    printf("%s\n", device.name.UTF8String);
    // One microtile, narrow last tiles, and a height that swaps the halves of the page cache (mfrp_s8_move)
    static const NSUInteger sizes[][2] = { { 5, 3 }, { 65, 47 }, { 131, 156 }, { 200, 512 } };
    for (int i = 0; i < 4; ++i) @autoreleasepool { single(sizes[i][0], sizes[i][1]); }
    images();
    multisample(65, 47);
    multisample(131, 156);
    printf("%s (%u checks, %u failures)\n", failures ? "FAILED" : "PASSED", checks, failures);
    return failures != 0;
}}
