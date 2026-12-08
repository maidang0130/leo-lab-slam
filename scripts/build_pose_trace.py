"""Build a private diagnostic copy of the existing RGB-D core (no installed files changed)."""
import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess


def replace_one(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Expected one source match for {old!r}; check this core revision")
    return text.replace(old, new)


def trace(stage, pose, stamp, frame_id, keyframe_id):
    return f'\ntrace_pose("{stage}", {pose}, {stamp}, {frame_id}, {keyframe_id});\n'


def tracking(source):
    current = ("mCurrentFrame.mTimeStamp", "mCurrentFrame.mnId", "pRef->mnId")
    update = "mLastFrame.SetPose(Tlr * pRef->GetPose());"
    source = replace_one(source, update,
                         trace("last_before_ref", "mLastFrame.GetPose()", *current) + update +
                         trace("last_after_ref", "mLastFrame.GetPose()", *current))
    stage_ref = "mpReferenceKF ? static_cast<long>(mpReferenceKF->mnId) : -1"
    current = ("mCurrentFrame.mTimeStamp", "mCurrentFrame.mnId", stage_ref)
    predict = "mCurrentFrame.SetPose(mVelocity * mLastFrame.GetPose());"
    source = replace_one(source, predict, predict + trace("motion_prediction", "mCurrentFrame.GetPose()", *current))
    motion = "// Optimize frame pose with all matches\n    Optimizer::PoseOptimization(&mCurrentFrame);"
    source = replace_one(source, motion, motion + trace("motion_fit", "mCurrentFrame.GetPose()", *current))
    done = "aux1 = 0, aux2 = 0;\n    for"
    # The other occurrence is a declaration; anchor this assignment to the end of the optimizer branch.
    source = replace_one(source, "    }\n\n    " + done,
                         "    }\n" + trace("local_fit", "mCurrentFrame.GetPose()", *current) + "\n    " + done)
    create = "mpReferenceKF = pKF;\n    mCurrentFrame.mpReferenceKF = pKF;"
    return replace_one(source, create, create + trace("new_kf", "pKF->GetPose()", *current))


def optimizer(source):
    begin = source.index("void Optimizer::LocalBundleAdjustment(KeyFrame *pKF, bool* pbStopFlag")
    end = source.index("\nvoid Optimizer::", begin+1)
    body = source[begin:end]
    write = "pKFi->SetPose(Tiw);"
    ids = ("pKFi->mTimeStamp", "pKF->mnId", "pKFi->mnId")
    body = replace_one(body, write, trace("ba_before", "pKFi->GetPose()", *ids) + write +
                       trace("ba_after", "pKFi->GetPose()", *ids))
    observation = "const int leftIndex = get<0>(mit->second);"
    body = replace_one(body, observation, observation + '''
                if (leftIndex >= 0 && std::getenv("LEO_TRACE_MATCHES")) {
                    const auto& pixel = pKFi->mvKeysUn[leftIndex].pt;
                    std::fprintf(stderr, "BA_OBS %lu %lu %.6f %lu %.4f %.4f %.4f\\n",
                                 pKF->mnId, pKFi->mnId, pKFi->mTimeStamp, pMP->mnId,
                                 pixel.x, pixel.y, pKFi->mvDepth[leftIndex]);
                }
''')
    start = "optimizer.initializeOptimization();"
    body = replace_one(body, start, start + '''
    if (std::getenv("LEO_FREEZE_BA")) {
        std::fprintf(stderr, "BA_GRAPH %lu %zu %zu %zu\\n", pKF->mnId,
                     vpEdgesStereo.size(), vpEdgesMono.size(), vpEdgesBody.size());
        for (auto *v : optimizer.activeVertices()) {
            if (auto *camera = dynamic_cast<g2o::VertexSE3Expmap*>(v)) {
                const auto pose = camera->estimate();
                const auto t = pose.translation();
                const auto q = pose.rotation();
                std::fprintf(stderr, "BA_CAMERA %lu %d %d %.17g %.17g %.17g %.17g %.17g %.17g %.17g\\n",
                    pKF->mnId, v->id(), int(v->fixed()), t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
            } else if (auto *point = dynamic_cast<g2o::VertexSBAPointXYZ*>(v)) {
                const auto xyz = point->estimate();
                std::fprintf(stderr, "BA_POINT %lu %d %.17g %.17g %.17g\\n",
                             pKF->mnId, v->id(), xyz.x(), xyz.y(), xyz.z());
            }
        }
        for (size_t i=0; i<vpEdgesStereo.size(); ++i) {
            auto *e = vpEdgesStereo[i];
            const auto uv = e->measurement();
            std::fprintf(stderr, "BA_EDGE %lu %d %d %lu %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\\n",
                         pKF->mnId, e->vertex(0)->id(), e->vertex(1)->id(), vpMapPointEdgeStereo[i]->mnId,
                         uv.x(), uv.y(), uv.z(), e->information()(0,0), e->fx, e->fy, e->cx, e->cy,
                         e->bf, e->robustKernel()->delta());
        }
    }
''')
    return source[:begin] + body + source[end:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="new, isolated directory for diagnostic objects and library")
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(exist_ok=False, parents=True)
    core = Path(os.environ.get("SQA_ROOT", Path.home()/"SQA-SLAM-ROS2")).resolve()
    build = core/"build"
    commands = json.loads((build/"compile_commands.json").read_text())
    link = shlex.split((build/"CMakeFiles/ORB_SLAM3.dir/link.txt").read_text())
    link[link.index("-o")+1] = str(out/"libORB_SLAM3.so")
    helper = '''
#include <cstdio>
#include <cstdlib>
#include "Thirdparty/Sophus/sophus/se3.hpp"
static void trace_pose(const char* stage, const Sophus::SE3f& tcw, double stamp, long frame, long key) {
    Eigen::Vector3f p = tcw.inverse().translation();
    std::fprintf(stderr, "POSE_TRACE %s %.6f %ld %ld %.8f %.8f %.8f\\n",
                 stage, stamp, frame, key, p.x(), p.y(), p.z());
}
'''
    for stem, instrument in [("Tracking", tracking), ("Optimizer", optimizer)]:
        original = core/"src"/(stem+".cc")
        cmd, = [c for c in commands if Path(c["file"]) == original]
        flags = shlex.split(cmd["command"])
        obj_index = flags.index("-o")+1
        obj = flags[obj_index]
        path = out/original.name
        path.write_text(helper + instrument(original.read_text()))
        flags[flags.index(str(original))] = str(path)
        flags[obj_index] = str(out/(stem+".o"))
        link[link.index(obj)] = flags[obj_index]
        print(f"Compiling {stem}", flush=True)
        subprocess.run(flags, cwd=cmd["directory"], check=True)
    subprocess.run(link, cwd=build, check=True)
    print(out/"libORB_SLAM3.so")


if __name__ == "__main__":
    main()
