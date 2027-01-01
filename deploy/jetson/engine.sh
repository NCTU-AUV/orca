# TensorRT 引擎：這台 Jetson 還沒有對應的引擎，或模型換過了，就轉（幾分鐘），轉完用 docs/sim/reference 的影像跟筆電上
# PyTorch 版的結果比對（ml/rfdetr/check_export.py），對不上就停下來，不會用一個錯的引擎下水。由 env.sh 載入。

WEIGHTS=../../ml/rfdetr/weights

# in_detector_image <指令...>：在偵測的映像裡跑一次性的指令（不影響在跑的 object_detector）
in_detector_image() { docker compose run --rm --no-deps -T object_detector "$@" < /dev/null; }

# 這台沒有對應的引擎才會轉。進度照樣印出來（tee 到 stderr），最後一行是引擎路徑
build_engine() {
  in_detector_image ros2 run orca_perception build_engine /model/rfdetr-large.onnx | tee /dev/stderr | tail -n 1
}
# 刪掉舊引擎和驗證紀錄再轉。不用它的 --force：轉到一半中斷的話舊引擎還在，下次會拿它去驗證
rebuild_engine() {
  rm -f "$WEIGHTS/$(basename "$ENGINE")" "$CHECKED"
  build_engine > /dev/null
}
check_engine() {
  echo "驗證 TensorRT 引擎（跟筆電上 PyTorch 版的結果比對）"
  in_detector_image python3 /rfdetr/check_export.py trt "$ENGINE" --ref /model/check_reference.json
}

prepare_engine() {
  # 引擎的檔名只有 GPU 和 TensorRT 版本，看不出是哪一份模型轉的。驗證通過時把模型三個檔（ONNX、類別名稱、參考答案）的
  # 指紋寫進 .checked，之後指紋不同就是模型換過了（update.sh 帶來新的），要重轉、重驗證
  MODEL_SUM=$(cd "$WEIGHTS" && sha256sum rfdetr-large.onnx rfdetr-large.json check_reference.json | sha256sum | cut -c1-64)
  # 平常映像、模型都沒變：.checked 記著同一個映像、同一份模型驗證過，就不用開容器去問引擎是哪一個
  IMAGE=$(docker image inspect -f '{{.Id}}' orca-perception-jetson)
  CHECKED=$(grep -lsF "image=$IMAGE sha256=$MODEL_SUM" "$WEIGHTS"/*.engine.checked | head -n 1) || true
  if [[ -n $CHECKED && -f ${CHECKED%.checked} ]]; then
    ENGINE=/model/$(basename "${CHECKED%.checked}")
  else
    ENGINE=$(build_engine)
    CHECKED=$WEIGHTS/$(basename "$ENGINE").checked
  fi
  CHECKED_SUM=$(sed -n 's/.*sha256=//p' "$CHECKED" 2> /dev/null || true)
  if [[ $CHECKED_SUM != "$MODEL_SUM" ]]; then
    if mission_running; then
      echo '任務在跑，引擎這次不轉也不驗證（會跟任務搶 GPU）。偵測模型換過的話，任務結束後再跑一次 ./up.sh' >&2
    else
      # 在跑的 object_detector（開機自動起的）可能載著舊引擎：先停掉，下面 up 的時候重新載入
      docker compose stop object_detector
      REBUILT=0
      if [[ -n $CHECKED_SUM ]]; then
        echo '偵測模型換過了，重轉 TensorRT 引擎（幾分鐘）'
        rebuild_engine
        REBUILT=1
      fi
      until check_engine; do
        if (( REBUILT )); then
          echo '重轉過的 TensorRT 引擎，結果還是跟 PyTorch 版對不上（見上面）。不要用這個引擎下水；' \
            '在筆電上重新匯出（ml/rfdetr/export_onnx.sh）、deploy/update.sh（輸入 m 換模型）之後再跑一次，或回報問題' >&2
          exit 1
        fi
        # 沒有指紋就不知道引擎是哪一份模型轉的（舊版的紀錄、上次驗證沒過或中斷，之後又換了模型），重轉一次再比對
        echo '結果對不上，引擎可能是別份模型轉的：重轉 TensorRT 引擎再比對一次（幾分鐘）'
        rebuild_engine
        REBUILT=1
      done
      date "+%Y-%m-%d %H:%M:%S 驗證通過 image=$IMAGE sha256=$MODEL_SUM" > "$CHECKED"
    fi
  elif ! grep -qF "image=$IMAGE " "$CHECKED"; then       # 舊版的紀錄，或重 build 過映像（引擎還是同一個）：補上映像，下次才不用再問
    date "+%Y-%m-%d %H:%M:%S 驗證通過 image=$IMAGE sha256=$MODEL_SUM" > "$CHECKED"
  fi
}
