// Foxglove User Script：把 /detections 拆成「每台相機 × 每個類別」的欄位，給 Plot 看偏移和分數。
// 偏移的定義跟 orca_mission 相同（src/orca_mission/orca_mission/perception.py），
// 但以畫面正中央為 0（mission 用 camera_info 的光心，差幾個像素）：
//   offset_x：框中心的水平位置，中央 0、右緣 +1、左緣 -1
//   offset_y：框中心的垂直位置，中央 0、下緣 +1、上緣 -1
//   width：框寬 / 畫面寬
// 每個類別只取那台相機這一幀分數最高的一個；這一幀沒看到時數值是 NaN（曲線會斷開）。
// 前視、底部共用 /detections，用 header.frame_id 分辨（src/orca_mission/config/orca.yaml）。
// 每收到一則就輸出兩台相機最新的一幀；超過 STALE_SEC 沒更新的相機當作沒看到。
// 只訂 /detections：輸入 topic 少一個 User Script 就整個不跑，所以不訂 camera_info，
// 畫面大小寫死成 IMAGE_SIZE（D435i 彩色、底部相機、模擬都是 640×480），相機解析度改了要一起改。
// 類別跟 ml/rfdetr/config/training_config.json 的 class_names 相同，模型換類別時要一起改。
// 改了這個檔要重新產生 layout：python3 tools/foxglove/make_layout.py
import { Input } from "./types";

export const inputs = ["/detections"];
export const output = "/studio_script/detections";

const FRONT_FRAME = "camera_color_optical_frame";
const BOTTOM_FRAME = "bottom_camera_optical_frame";
const STALE_SEC = 1.0;

type Stat = {
  score: number;
  offset_x: number;
  offset_y: number;
  width: number;
};

// 輸出型別要整個寫開：User Script 的輸出不支援交集（A & B）、Record 這類型別
type Camera = {
  count: number; // 這一幀的偵測數（模型門檻以上，不分類別）
  best_label: string; // 這一幀分數最高的類別，沒看到時是空字串
  best: Stat; // 分數最高的那一個
  gate: Stat;
  qualification_gate: Stat;
  orange_flare: Stat;
  red_flare: Stat;
  yellow_flare: Stat;
  blue_flare: Stat;
  red_drum: Stat;
  blue_drum: Stat;
};

type Scores = {
  gate: number;
  qualification_gate: number;
  orange_flare: number;
  red_flare: number;
  yellow_flare: number;
  blue_flare: number;
  red_drum: number;
  blue_drum: number;
};

type Output = {
  camera: string; // 這次是哪台相機的新偵測：front、bottom
  front: Camera;
  bottom: Camera;
  score: Scores; // 每個類別在兩台相機裡的最高分
};

const LABELS = [
  "gate",
  "qualification_gate",
  "orange_flare",
  "red_flare",
  "yellow_flare",
  "blue_flare",
  "red_drum",
  "blue_drum",
] as const;

const IMAGE_SIZE: Record<string, { width: number; height: number }> = {
  front: { width: 640, height: 480 },
  bottom: { width: 640, height: 480 },
};

const latest: Record<string, { t: number; cam: Camera }> = {};

function none(): Stat {
  return { score: NaN, offset_x: NaN, offset_y: NaN, width: NaN };
}

function empty(): Camera {
  const cam: any = { count: 0, best_label: "", best: none() };
  for (const l of LABELS) {
    cam[l] = none();
  }
  return cam as Camera;
}

function seconds(t: { sec: number; nsec: number }): number {
  return t.sec + t.nsec * 1e-9;
}

export default function script(event: Input<"/detections">): Output | undefined {
  const msg = event.message;
  const frameId = msg.header.frame_id;
  const name = frameId === FRONT_FRAME ? "front" : frameId === BOTTOM_FRAME ? "bottom" : undefined;
  if (name == undefined) {
    return undefined;
  }
  const k = IMAGE_SIZE[name]!;
  const cam: any = empty();
  cam.count = msg.detections.length;
  for (const d of msg.detections) {
    const h = d.results[0]?.hypothesis;
    if (h == undefined) {
      continue;
    }
    const stat: Stat = {
      score: h.score,
      offset_x: (d.bbox.center.position.x - k.width / 2) / (k.width / 2),
      offset_y: (d.bbox.center.position.y - k.height / 2) / (k.height / 2),
      width: d.bbox.size_x / k.width,
    };
    const prev: Stat | undefined = cam[h.class_id];
    if (prev != undefined && !(prev.score >= h.score)) {
      cam[h.class_id] = stat;
    }
    if (!(cam.best.score >= h.score)) {
      cam.best = stat;
      cam.best_label = h.class_id;
    }
  }

  const now = seconds(event.receiveTime);
  latest[name] = { t: now, cam: cam as Camera };
  const current = (n: string): Camera => {
    const c = latest[n];
    return c != undefined && now - c.t <= STALE_SEC ? c.cam : empty();
  };
  const front = current("front");
  const bottom = current("bottom");
  const score: any = {};
  for (const l of LABELS) {
    const f = front[l].score;
    const b = bottom[l].score;
    score[l] = Number.isNaN(f) ? b : Number.isNaN(b) ? f : Math.max(f, b);
  }
  return { camera: name, front, bottom, score: score as Scores };
}
