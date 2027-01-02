#pragma once
#include "dart/nv21_pipeline.hpp"
#include "ax_vin_api.h"
#include "ax_sys_api.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>
// A lease owns one borrowed VIN frame; mappings are shared by its VIN session.
struct VinLeaseStats {
    std::atomic<std::uint64_t> acquired{0}, released{0}, release_errors{0}, map_errors{0};

    void clear_mappings() {
        std::lock_guard<std::mutex> lock(mappings_mutex_);
        for(auto &entry:mappings_) entry.mapping.reset();
    }
    ~VinLeaseStats() { clear_mappings(); }

private:
    struct Mapping {
        void *address;
        AX_U32 bytes;
        std::atomic<std::uint64_t> *errors;
        std::mutex invalidate_mutex;
        Mapping(void *p, AX_U32 n, std::atomic<std::uint64_t> *e):address(p),bytes(n),errors(e){}
        bool invalidate(AX_U64 physical) {
            std::lock_guard<std::mutex> lock(invalidate_mutex);
            return AX_SYS_MinvalidateCache(physical,address,bytes)==0;
        }
        ~Mapping() { if(address && AX_SYS_Munmap(address,bytes)) ++*errors; }
    };
    struct CachedMapping {
        AX_U64 physical=0;
        AX_U32 bytes=0;
        std::uint64_t last_used=0;
        std::shared_ptr<Mapping> mapping;
    };
    static constexpr std::size_t mapping_capacity_=20;
    std::array<CachedMapping,mapping_capacity_> mappings_{};
    std::mutex mappings_mutex_;
    std::uint64_t mapping_clock_=0;

    std::shared_ptr<Mapping> acquire_mapping(AX_U64 physical, AX_U32 bytes) {
        std::lock_guard<std::mutex> lock(mappings_mutex_);
        for(auto &entry:mappings_)
            if(entry.mapping && entry.physical==physical && entry.bytes==bytes) {
                entry.last_used=++mapping_clock_;
                return entry.mapping;
            }
        CachedMapping *slot=nullptr;
        for(auto &entry:mappings_) if(!entry.mapping) {slot=&entry;break;}
        if(!slot)
            for(auto &entry:mappings_)
                if(entry.mapping.use_count()==1 && (!slot || entry.last_used<slot->last_used)) slot=&entry;
        void *address=AX_SYS_MmapCache(physical,bytes);
        if(!address) return {};
        std::shared_ptr<Mapping> mapping;
        try { mapping=std::make_shared<Mapping>(address,bytes,&map_errors); }
        catch(...) {
            if(AX_SYS_Munmap(address,bytes)) ++map_errors;
            throw;
        }
        if(slot) {
            slot->physical=physical;slot->bytes=bytes;slot->last_used=++mapping_clock_;
            slot->mapping=mapping;
        }
        return mapping;
    }
    friend class VinNv21Frame;
};
class VinNv21Frame final : public dart::Nv21Frame {
    std::shared_ptr<VinLeaseStats> stats_;
    AX_IMG_INFO_T image_{};
    bool owned_=false;
    std::uint32_t y_bytes_=0,vu_bytes_=0;
    std::shared_ptr<VinLeaseStats::Mapping> y_mapping_,vu_mapping_;
    std::mutex map_mutex_;
    bool ready_=false;
public:
    explicit VinNv21Frame(std::shared_ptr<VinLeaseStats> stats):stats_(std::move(stats)){}
    void adopt(const AX_IMG_INFO_T &image, std::uint64_t received) noexcept {
        image_=image;owned_=true;++stats_->acquired;
        metadata={image.tFrameInfo.stVFrame.u64SeqNum,image.tFrameInfo.stVFrame.u64PTS,received};
    }
    dart::Nv21View map() override {
        std::lock_guard<std::mutex> lock(map_mutex_);
        const auto &f=image_.tFrameInfo.stVFrame;
        if(!owned_ || f.enImgFormat!=AX_FORMAT_YUV420_SEMIPLANAR_VU ||
           !f.u32Width || !f.u32Height || f.u32Width%2 || f.u32Height%2 ||
           f.u32PicStride[0]<f.u32Width || f.u32PicStride[0]>16384 || f.u32Height>4096)
            throw std::runtime_error("unexpected VIN NV21 layout");
        const unsigned uv_stride=f.u32PicStride[1] ? f.u32PicStride[1] : f.u32PicStride[0];
        if(uv_stride<f.u32Width || uv_stride>16384) throw std::runtime_error("invalid UV stride");
        y_bytes_=f.u32PicStride[0]*f.u32Height;vu_bytes_=uv_stride*(f.u32Height/2);
        if(f.u32FrameSize<y_bytes_+vu_bytes_) throw std::runtime_error("truncated VIN frame");
        const std::uint64_t uv_phy=f.u64PhyAddr[1] ? f.u64PhyAddr[1] : f.u64PhyAddr[0]+y_bytes_;
        if(!y_mapping_ || !vu_mapping_) {
            auto y_mapping=stats_->acquire_mapping(f.u64PhyAddr[0],y_bytes_);
            auto vu_mapping=stats_->acquire_mapping(uv_phy,vu_bytes_);
            if(!y_mapping || !vu_mapping) {
                ++stats_->map_errors; throw std::runtime_error("VIN DMA map/invalidate failed");
            }
            y_mapping_=std::move(y_mapping);vu_mapping_=std::move(vu_mapping);
        }
        if(!ready_) {
            const bool y_fresh=y_mapping_->invalidate(f.u64PhyAddr[0]);
            const bool vu_fresh=vu_mapping_->invalidate(uv_phy);
            if(!y_fresh || !vu_fresh) {
                ++stats_->map_errors; throw std::runtime_error("VIN DMA map/invalidate failed");
            }
            ready_=true;
        }
        return {static_cast<const uint8_t*>(y_mapping_->address),static_cast<const uint8_t*>(vu_mapping_->address),
                static_cast<int>(f.u32Width),static_cast<int>(f.u32Height),
                static_cast<int>(f.u32PicStride[0]),static_cast<int>(uv_stride)};
    }
    ~VinNv21Frame() override {
        if(owned_) {
            if(AX_VIN_ReleaseYuvFrame(0,AX_VIN_CHN_ID_MAIN,&image_)) ++stats_->release_errors;
            ++stats_->released;
        }
    }
};
