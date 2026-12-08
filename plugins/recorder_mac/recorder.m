// Hawkeye recorder plugin for macOS. Encodes the frames Hawkeye hands it to an H.264 MP4 with the
// system's own encoder, so nothing else has to be installed.
#import <AVFoundation/AVFoundation.h>
#import <Accelerate/Accelerate.h>
#import <CoreVideo/CoreVideo.h>

static AVAssetWriter *s_writer;
static AVAssetWriterInput *s_input;
static AVAssetWriterInputPixelBufferAdaptor *s_adaptor;
static int s_w, s_h;
static CMTime s_last;
static double s_first;   // time of the first frame, so the video starts on a picture
static int s_offline;    // an offline render waits for the encoder and keeps every frame

// starts a recording in ~/Movies/Hawkeye. Returns 0 and the file's path on success
int hk_rec_start(int w, int h, int offline, char *path_out, int path_cap) {
    @autoreleasepool {
        s_w = w & ~1; s_h = h & ~1;   // H.264 takes even sizes
        NSString *dir = [NSHomeDirectory() stringByAppendingPathComponent:@"Movies/Hawkeye"];
        [[NSFileManager defaultManager] createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
        NSDateFormatter *fmt = [NSDateFormatter new];
        fmt.dateFormat = @"yyyy-MM-dd 'at' HH.mm.ss";
        NSString *path = [dir stringByAppendingPathComponent:
                          [NSString stringWithFormat:@"Hawkeye %@.mp4", [fmt stringFromDate:[NSDate date]]]];

        NSError *err = nil;
        s_writer = [AVAssetWriter assetWriterWithURL:[NSURL fileURLWithPath:path] fileType:AVFileTypeMPEG4 error:&err];
        if (!s_writer) { NSLog(@"hawkeye recorder: %@", err); return 1; }
        // H.264 up to 4096 by 2304, HEVC past that
        bool hevc = s_w > 4096 || s_h > 2304;
        NSDictionary *settings = hevc ? @{
            AVVideoCodecKey: AVVideoCodecTypeHEVC,
            AVVideoWidthKey: @(s_w),
            AVVideoHeightKey: @(s_h),
            AVVideoCompressionPropertiesKey: @{ AVVideoAverageBitRateKey: @((long)s_w * s_h * 2) },
        } : @{
            AVVideoCodecKey: AVVideoCodecTypeH264,
            AVVideoWidthKey: @(s_w),
            AVVideoHeightKey: @(s_h),
            AVVideoCompressionPropertiesKey: @{
                AVVideoAverageBitRateKey: @((long)s_w * s_h * 4),
                AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel,
            },
        };
        s_input = [AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeVideo outputSettings:settings];
        s_offline = offline;
        s_input.expectsMediaDataInRealTime = !offline;
        s_adaptor = [AVAssetWriterInputPixelBufferAdaptor
            assetWriterInputPixelBufferAdaptorWithAssetWriterInput:s_input
            sourcePixelBufferAttributes:@{
                (id)kCVPixelBufferPixelFormatTypeKey: @(kCVPixelFormatType_32BGRA),
                (id)kCVPixelBufferWidthKey: @(s_w),
                (id)kCVPixelBufferHeightKey: @(s_h),
            }];
        if (![s_writer canAddInput:s_input]) { s_writer = nil; return 1; }
        [s_writer addInput:s_input];
        if (![s_writer startWriting]) { NSLog(@"hawkeye recorder: %@", s_writer.error); s_writer = nil; return 1; }
        [s_writer startSessionAtSourceTime:kCMTimeZero];
        s_last = kCMTimeInvalid;
        s_first = -1;
        snprintf(path_out, path_cap, "%s", path.fileSystemRepresentation);
        return 0;
    }
}

// one frame, RGBA rows bottom first, t seconds after the start. In real time a frame the encoder is not
// ready for is dropped. Offline it waits
void hk_rec_frame(const unsigned char *rgba, int w, int h, double t) {
    @autoreleasepool {
        if (!s_writer || w < s_w || h < s_h) return;
        for (int i = 0; s_offline && !s_input.readyForMoreMediaData && i < 4000; i++) usleep(500);
        if (!s_input.readyForMoreMediaData) return;
        if (s_first < 0) s_first = t;
        CMTime pts = CMTimeMakeWithSeconds(t - s_first, 60000);
        if (CMTIME_IS_VALID(s_last) && CMTimeCompare(pts, s_last) <= 0) return;   // times have to rise
        CVPixelBufferRef buf = NULL;
        if (CVPixelBufferPoolCreatePixelBuffer(NULL, s_adaptor.pixelBufferPool, &buf) != kCVReturnSuccess) return;
        CVPixelBufferLockBaseAddress(buf, 0);
        // swap red and blue and turn the picture the right way up, row by row
        uint8_t *out = CVPixelBufferGetBaseAddress(buf);
        size_t out_row = CVPixelBufferGetBytesPerRow(buf);
        const uint8_t rgba_to_bgra[4] = { 2, 1, 0, 3 };
        for (int y = 0; y < s_h; y++) {
            vImage_Buffer src = { (void *)(rgba + (size_t)(h - 1 - y) * w * 4), 1, (vImagePixelCount)s_w, (size_t)w * 4 };
            vImage_Buffer dst = { out + (size_t)y * out_row, 1, (vImagePixelCount)s_w, out_row };
            vImagePermuteChannels_ARGB8888(&src, &dst, rgba_to_bgra, kvImageNoFlags);
        }
        CVPixelBufferUnlockBaseAddress(buf, 0);
        if ([s_adaptor appendPixelBuffer:buf withPresentationTime:pts]) s_last = pts;
        CVPixelBufferRelease(buf);
    }
}

// finishes the file and waits for it
void hk_rec_stop(void) {
    @autoreleasepool {
        if (!s_writer) return;
        [s_input markAsFinished];
        dispatch_semaphore_t done = dispatch_semaphore_create(0);
        [s_writer finishWritingWithCompletionHandler:^{ dispatch_semaphore_signal(done); }];
        dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC));
        s_writer = nil; s_input = nil; s_adaptor = nil;
    }
}
