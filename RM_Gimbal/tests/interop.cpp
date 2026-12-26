// Offline wire-level test. Compile with the team's unmodified src/protocol.cpp.
#include <vector>
#include "rmv/protocol.hpp"
#include "rm_vision_link.h"
#include <cassert>
#include <cstdio>

static void emit(unsigned at, const std::vector<std::uint8_t> &frame) {
    std::printf("%u", at);
    if (!frame.empty()) std::putchar(' ');
    for (auto b : frame) std::printf("%02x", unsigned(b));
    std::putchar('\n');
}

int main() {
    std::uint8_t tx[16]{};
    rmv::FrameParser parser;
    rmv::CommandDispatcher cmd(rmv::Color::Red);
    for (unsigned n=1;n<=2;n++) {
        auto len=n==1 ? rmv_build_set_color(1,RMV_COLOR_BLUE,tx,sizeof tx)
                      : rmv_build_ping(2,tx,sizeof tx);
        const auto frames=parser.feed(tx,len);
        assert(frames.size()==1 && frames[0].seq==n);
        const auto ack=cmd.handle(frames[0]);
        assert(ack && ack->size()==11 && cmd.activeColor()==rmv::Color::Blue);
        rmv_parser_t rx{};
        rmv_frame_t decoded{};
        int rc=0;
        for (auto byte:*ack) rc=rmv_parser_push(&rx,byte,&decoded);
        rmv_ack_t result{};
        assert(rc==1 && decoded.type==RMV_MSG_ACK && decoded.seq==n);
        assert(rmv_parse_ack(decoded.payload,decoded.payload_len,&result)==0);
        assert(result.result==RMV_ACK_OK && result.acked_type==frames[0].type);
    }

    rmv::AimTelemetry a{0u,65535u,7,rmv::TrackingState::Tracking,rmv::Color::Blue,
                        95,true,440,300,86,46,375,250};
    emit(0,rmv::buildAimFrame(a));
    a.frameSeq++; a.uptimeMs=33;
    const auto next=rmv::buildAimFrame(a);
    emit(33,next);
    emit(66,next);
    auto bad=next;
    bad.back()^=1;
    emit(90,bad);
    emit(100,rmv::buildAimFrame(rmv::makeInvalidAim(100,65537,rmv::TrackingState::Lost,a.color)));
    emit(182,{});
    emit(183,{});
    emit(250,{});
    a.frameSeq=65538; a.uptimeMs=300; a.targetId=8;
    a.centerX=200; a.centerY=180; a.errorX=-375; a.errorY=-250;
    emit(300,rmv::buildAimFrame(a));
    emit(333,{});
    emit(600,{});
}
