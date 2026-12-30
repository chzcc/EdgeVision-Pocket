#include "record/record_policy.hpp"
#ifdef POCKET_TEST_VPU_ENCODER
#include "record/vpu_recorder.hpp"
#endif

#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <limits>
#include <thread>

namespace {
using namespace pocket::record;

void require(bool condition, const char* message) {
    if (condition) return;
    std::cerr << message << '\n';
    std::exit(1);
}

FramePtr frame(std::uint32_t id, std::uint64_t pts_ns) {
    return std::make_shared<Frame>(Frame{id, pts_ns, {}});
}

void record_backpressure() {
    BoundedRecordQueue queue(3);
    require(queue.offer(frame(1, 0)), "first PTS zero should be accepted");
    std::promise<void> writing;
    std::promise<void> disk_ready;
    auto disk = disk_ready.get_future();
    std::thread consumer([&] {
        auto next = queue.take();
        require(next && next->id == 1, "worker took the wrong first frame");
        writing.set_value();
        disk.wait();
    });
    writing.get_future().wait();
    const auto start = std::chrono::steady_clock::now();
    for (std::uint32_t id = 2; id <= 8; ++id) {
        require(queue.offer(frame(id, id * 1000)), "capture stalled while disk was blocked");
    }
    require(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(250),
            "queue offers waited for disk");
    require(!queue.offer(frame(9, 8000)), "duplicate PTS was accepted");
    require(!queue.offer(frame(9, 7999)), "regressed PTS was accepted");
    disk_ready.set_value();
    consumer.join();
    queue.finish();
    for (unsigned id = 6; id <= 8; ++id) {
        auto next = queue.take();
        require(next && next->id == id, "full queue did not discard the oldest frame");
    }
    require(!queue.take(), "finished queue failed to drain");
    const auto stats = queue.stats();
    require(stats.dropped_full == 4 && stats.rejected_pts == 2 && stats.max_depth == 3,
            "incorrect recording counters");
}

void record_space() {
    BoundedRecordQueue queue(2);
    require(queue.check_space(2 * 1024 * 1024, 2), "exact threshold must be allowed");
    require(queue.offer(frame(1, 1)), "queue rejected a frame before low space");
    require(!queue.check_space(2 * 1024 * 1024 - 1, 2), "low-space threshold failed");
    require(!queue.take(), "low-space shutdown retained pending writes");
    require(!queue.offer(frame(2, 2)), "low-space shutdown accepted new frames");
    require(!queue.check_space(3 * 1024 * 1024, 2), "low-space shutdown rearmed itself");
    require(queue.stats().low_space && queue.stats().dropped_stopped == 2,
            "low-space shutdown counters differ");
}

void snapshot_epochs() {
    SnapshotController snapshots;
    HighResRing ring(3);
    unsigned saved = 0;
    for (std::uint64_t epoch = 1; epoch <= 20; ++epoch) {
        require(snapshots.authorize(epoch, 7), "snapshot authorization failed");
        const auto begin = epoch * 1'000'000'000;
        SnapshotObservation obs{epoch, 7, 0, 0, true, 0.1, -0.1};
        for (unsigned step = 0; step <= 5; ++step) {
            obs.observed_ns = begin + step * 100'000'000;
            obs.frame_id = static_cast<std::uint32_t>(epoch) * 10 + step;
            if (step != 5 || epoch != 18) ring.push(frame(obs.frame_id, obs.observed_ns));
            if (step < 5) {
                require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::waiting,
                        "snapshot triggered before 500 ms");
            }
        }
        if (epoch == 18) {
            const auto result = snapshots.observe(obs, obs.observed_ns, ring);
            require(result.status == ShotStatus::missing_frame && !result.frame &&
                    result.complete_write(true) == ShotStatus::missing_frame,
                    "missing frame fell back to another frame or was reported saved");
            continue;
        }
        if (epoch == 19) {
            require(snapshots.observe(obs, obs.observed_ns + 200'000'001, ring).status == ShotStatus::late,
                    "late observation was accepted");
            continue;
        }
        const auto result = snapshots.observe(obs, obs.observed_ns, ring);
        require(result.status == ShotStatus::ready && result.frame && result.frame->id == obs.frame_id,
                "snapshot selected the wrong frame");
        if (epoch == 20) {
            require(result.complete_write(false) == ShotStatus::write_failed, "write failure reported success");
        } else {
            require(result.complete_write(true) == ShotStatus::saved, "committed snapshot reported failure");
            ++saved;
        }
        require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::duplicate,
                "epoch yielded another snapshot");
    }
    require(saved == 17, "wrong successful snapshot count");
    require(!snapshots.authorize(20, 7), "previous epoch rearmed");
    snapshots.revoke();
    require(snapshots.observe({20, 7, 200, 21'000'000'000, true, 0, 0}, 21'000'000'000, ring).status ==
                ShotStatus::unauthorized, "revoked epoch accepted");
}

void snapshot_invalid_observation() {
    SnapshotController snapshots;
    HighResRing ring(1);
    require(snapshots.authorize(1, 7), "cannot authorize snapshots");
    SnapshotObservation obs{1, 7, 1, 1'000'000'000, true, 0, 0};
    require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::waiting, "early shot");
    require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::out_of_order,
            "repeated observations counted toward dwell");
    for (unsigned step = 1; step < 6; ++step) {
        obs.observed_ns += 100'000'000;
        require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::waiting,
                "invalid observation did not reset dwell");
    }
    obs.observed_ns += 100'000'000;
    obs.subject = 8;
    ring.push(frame(obs.frame_id, obs.observed_ns));
    require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::wrong_subject,
            "wrong subject allowed a snapshot");
    obs.subject = 7;
    obs.pitch_deg_s = std::numeric_limits<double>::quiet_NaN();
    require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::waiting,
            "invalid angular rate allowed a snapshot");
    obs.pitch_deg_s = 0;
    obs.observed_ns += 500'000'000;
    require(snapshots.observe(obs, obs.observed_ns, ring).status == ShotStatus::waiting,
            "observation gap counted toward dwell");
}

#ifdef POCKET_TEST_VPU_ENCODER
void recorder_status() {
    using namespace std::chrono_literals;
    auto temporary = (std::filesystem::temp_directory_path() / "pocket-vpu-XXXXXX").string();
    require(mkdtemp(temporary.data()) != nullptr, "cannot create recorder fixture");
    const std::filesystem::path directory(temporary);
    VpuRecorder recorder;
    const auto wait_for = [&](auto predicate) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (!predicate()) {
            require(std::chrono::steady_clock::now() < deadline, "recorder fixture timed out");
            std::this_thread::sleep_for(1ms);
        }
    };
    require(recorder.status().state == VpuState::Idle, "new recorder is not idle");
    recorder.start(directory / "recording", {2, 250, 0});
    const auto started = recorder.status().state;
    require(started == VpuState::Starting || started == VpuState::Recording, "invalid startup state");
    wait_for([&] { return recorder.status().state == VpuState::Recording; });

    const auto pixels = std::vector<std::uint8_t>(record_bytes);
    const auto submit = [&](std::uint32_t id, std::uint64_t pts) {
        const auto input = std::make_shared<Frame>(Frame{id, pts, pixels});
        wait_for([&] { return recorder.offer(input); });
    };
    submit(1, 1000);
    submit(2, 2000);
    const auto duplicate = std::make_shared<Frame>(Frame{3, 2000, pixels});
    require(!recorder.offer(duplicate), "recorder accepted duplicate PTS");
    const auto live = recorder.status();
    require(live.state == VpuState::Recording && live.queue_depth <= 2 && live.dropped >= 1,
            "recording queue depth or drops not reported");

    VpuStats final;
    std::thread stopping([&] { final = recorder.stop(); });
    wait_for([&] { return recorder.status().state == VpuState::Draining; });
    stopping.join();
    const auto stopped = recorder.status();
    require(stopped.state == VpuState::Stopped && stopped.queue_depth == 0 && stopped.encoded == 2 &&
            stopped.encoded == final.encoded && stopped.last_pts_us == 1 && stopped.error.empty(),
            "recorder did not retain the drained result");

    recorder.start(directory / "invalid", {2, 0, 0});
    const auto malformed = frame(5, 5000);
    wait_for([&] { return recorder.offer(malformed); });
    wait_for([&] { return recorder.status().state == VpuState::Failed; });
    require(!recorder.offer(malformed), "failed recorder accepted another frame");
    require(recorder.status().error == "invalid 1080p NV12 size" && recorder.status().queue_depth == 0,
            "recorder error or failure depth not reported");
    require(recorder.stop().error == "invalid 1080p NV12 size" && recorder.status().state == VpuState::Failed,
            "recorder lost the failure when stopped");
    std::filesystem::remove_all(directory);
}
#endif
}

int main() {
    record_backpressure();
    record_space();
    snapshot_epochs();
    snapshot_invalid_observation();
#ifdef POCKET_TEST_VPU_ENCODER
    recorder_status();
#endif
    std::cout << "record backpressure and 20 snapshot epochs passed\n";
}
