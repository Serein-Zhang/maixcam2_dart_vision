#include "../tools/os04a10_highfps/vin_nv21_frame.hpp"
#include <array>
#include <atomic>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>
#define CHECK(x) do {if(!(x)) throw std::runtime_error(#x);} while(0)

static std::array<unsigned char,16384> dma_pixels{},mapped_pixels{};
static std::atomic<int> mapped{0},unmapped{0},invalidated{0},released{0},fail_map{0},fail_invalidate_call{0};
static std::atomic<bool> fail_release{false},fail_unmap{false};
static std::size_t offset(AX_U64 address) { return static_cast<std::size_t>(address-1000); }
static void reset_mocks(int map_failure=0,int invalidate_failure_call=0,
                        bool release_failure=false,bool unmap_failure=false) {
    mapped=0;unmapped=0;invalidated=0;released=0;fail_map=map_failure;
    fail_invalidate_call=invalidate_failure_call;fail_release=release_failure;fail_unmap=unmap_failure;
    dma_pixels.fill(0);mapped_pixels.fill(0);
}
extern "C" {
AX_VOID *AX_SYS_MmapCache(AX_U64 address,AX_U32) {
    const int call=++mapped;
    if(call==fail_map) return nullptr;
    return mapped_pixels.data()+offset(address);
}
AX_S32 AX_SYS_MinvalidateCache(AX_U64 address,AX_VOID *pointer,AX_U32 bytes) {
    const int call=++invalidated;
    if(call==fail_invalidate_call) return -1;
    std::memcpy(pointer,dma_pixels.data()+offset(address),bytes);
    return 0;
}
AX_S32 AX_SYS_Munmap(AX_VOID*,AX_U32) {++unmapped;return fail_unmap?-1:0;}
AX_S32 AX_VIN_ReleaseYuvFrame(AX_U8,AX_VIN_CHN_ID_E,const AX_IMG_INFO_T*) {
    ++released;return fail_release?-1:0;
}
}
static AX_IMG_INFO_T make_image(AX_U64 y=1000,AX_U64 vu=1064,AX_U32 height=8,
                                AX_U32 y_stride=8,AX_U32 vu_stride=8) {
    AX_IMG_INFO_T image{};auto &f=image.tFrameInfo.stVFrame;
    f.enImgFormat=AX_FORMAT_YUV420_SEMIPLANAR_VU;f.u32Width=8;f.u32Height=height;
    f.u32PicStride[0]=y_stride;f.u32PicStride[1]=vu_stride;
    f.u32FrameSize=y_stride*height+vu_stride*(height/2);
    f.u64PhyAddr[0]=y;f.u64PhyAddr[1]=vu;
    return image;
}

static void test_reuse_freshness_and_layout() {
    reset_mocks();
    auto stats=std::make_shared<VinLeaseStats>();
    const auto image=make_image();
    const unsigned char *y_pointer=nullptr,*vu_pointer=nullptr;
    dma_pixels[0]=11;dma_pixels[64]=22;
    {
        VinNv21Frame lease(stats);lease.adopt(image,1);
        const auto view=lease.map();
        CHECK(view.y==mapped_pixels.data() && view.vu==mapped_pixels.data()+64);
        CHECK(view.y[0]==11 && view.vu[0]==22 && invalidated==2);
        y_pointer=view.y;vu_pointer=view.vu;
        dma_pixels[0]=99;dma_pixels[64]=99;
        const auto again=lease.map();
        CHECK(again.y==y_pointer && again.vu==vu_pointer);
        CHECK(again.y[0]==11 && again.vu[0]==22 && invalidated==2);
    }
    CHECK(released==1 && unmapped==0);
    dma_pixels[0]=33;dma_pixels[64]=44;
    {
        VinNv21Frame lease(stats);lease.adopt(image,2);
        const auto view=lease.map();
        CHECK(view.y==y_pointer && view.vu==vu_pointer);
        CHECK(view.y[0]==33 && view.vu[0]==44);
    }
    CHECK(mapped==2 && invalidated==4 && released==2 && unmapped==0);

    {
        const auto changed=make_image(1000,2000,10,16,12);
        VinNv21Frame lease(stats);lease.adopt(changed,3);
        const auto view=lease.map();
        CHECK(view.width==8 && view.height==10 && view.y_stride==16 && view.vu_stride==12);
        CHECK(view.vu==mapped_pixels.data()+1000 && view.vu!=view.y+view.y_stride*view.height);
    }
    {
        const auto contiguous=make_image(3000,0);
        VinNv21Frame lease(stats);lease.adopt(contiguous,4);
        const auto view=lease.map();
        CHECK(view.vu==view.y+64);
    }
    CHECK(mapped==6 && released==4);
    stats->clear_mappings();
    CHECK(unmapped==6);
    stats->clear_mappings();
    CHECK(unmapped==6);
    CHECK(stats->acquired==4 && stats->released==4);
}

static void test_failure_injection_and_layout_errors() {
    for(int mode=0;mode<5;++mode) {
        reset_mocks(mode==1?2:0,mode==2?2:0,mode==3,mode==4);
        auto stats=std::make_shared<VinLeaseStats>();
        {
            VinNv21Frame lease(stats);lease.adopt(make_image(),100);
            bool threw=false;
            try {
                const auto view=lease.map();
                CHECK(view.y==mapped_pixels.data() && view.vu==mapped_pixels.data()+64);
                CHECK(invalidated==2);
            } catch(const std::runtime_error&) {threw=true;}
            CHECK(threw==(mode==1 || mode==2));
            CHECK(invalidated==(mode==1?0:2));
            if(mode==2) {
                dma_pixels[0]=55;dma_pixels[64]=66;
                const auto retry=lease.map();
                CHECK(retry.y[0]==55 && retry.vu[0]==66 && invalidated==4);
            }
            CHECK(released==0);
        }
        CHECK(stats->acquired==1 && stats->released==1 && released==1 && unmapped==0);
        stats->clear_mappings();
        CHECK(unmapped==mapped-(mode==1?1:0));
        CHECK((stats->release_errors!=0)==(mode==3));
        CHECK((stats->map_errors!=0)==(mode==1 || mode==2 || mode==4));
        CHECK(invalidated==(mode==1?0:(mode==2?4:2)));
    }
    reset_mocks();
    auto stats=std::make_shared<VinLeaseStats>();
    {
        auto bad=make_image();bad.tFrameInfo.stVFrame.u32Width=7;
        VinNv21Frame lease(stats);lease.adopt(bad,200);
        bool threw=false;
        try { (void)lease.map(); } catch(const std::runtime_error&) {threw=true;}
        CHECK(threw && mapped==0 && stats->map_errors==0);
    }
    CHECK(stats->acquired==1 && stats->released==1 && released==1);
}

static void test_clear_waits_for_lease_and_destructor_fallback() {
    reset_mocks();
    auto stats=std::make_shared<VinLeaseStats>();
    auto lease=std::make_unique<VinNv21Frame>(stats);
    lease->adopt(make_image(),1);
    const auto view=lease->map();
    stats->clear_mappings();
    CHECK(view.y[0]==0 && unmapped==0);
    lease.reset();
    CHECK(released==1 && unmapped==2);
    stats->clear_mappings();
    CHECK(unmapped==2);

    reset_mocks();
    {
        auto fallback=std::make_shared<VinLeaseStats>();
        {
            VinNv21Frame last(fallback);last.adopt(make_image(),2);
            (void)last.map();
        }
        CHECK(unmapped==0);
        fallback.reset();
    }
    CHECK(unmapped==2);
}

static void test_capacity_and_concurrency() {
    reset_mocks();
    auto stats=std::make_shared<VinLeaseStats>();
    auto map_once=[&](int i) {
        const AX_U64 y=1000+i*128;
        VinNv21Frame lease(stats);lease.adopt(make_image(y,y+64),i);
        (void)lease.map();
    };
    for(int i=0;i<10;++i) map_once(i);
    CHECK(mapped==20 && released==10 && unmapped==0);
    map_once(0);
    CHECK(mapped==20);
    map_once(10);
    CHECK(mapped==22 && unmapped==2);
    map_once(0);
    CHECK(mapped==22);
    map_once(1);
    CHECK(mapped==24 && unmapped==4);
    stats->clear_mappings();
    CHECK(unmapped==mapped);

    reset_mocks();
    stats=std::make_shared<VinLeaseStats>();
    std::atomic<bool> good{true};
    std::vector<std::thread> workers;
    for(int i=0;i<8;++i) workers.emplace_back([&,i] {
        VinNv21Frame lease(stats);lease.adopt(make_image(),i);
        const auto view=lease.map();
        if(view.y!=mapped_pixels.data() || view.vu!=mapped_pixels.data()+64) good=false;
    });
    for(auto &worker:workers) worker.join();
    CHECK(good && mapped==2 && invalidated==16 && released==8 && unmapped==0);
    CHECK(stats->acquired==8 && stats->released==8);
    stats->clear_mappings();
    CHECK(unmapped==2);
}

int main() {
    test_reuse_freshness_and_layout();
    test_failure_injection_and_layout_errors();
    test_clear_waits_for_lease_and_destructor_fallback();
    test_capacity_and_concurrency();
    std::cout<<"VIN session mapping reuse, freshness, cleanup and failures passed\n";
}
