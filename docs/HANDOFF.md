# gilt-steed 接手紀錄

## 施工前查核與適用條件

- **查核日期與規範基準**：`2026-12-30`｜依據 `webapp-kit/NEW-APP-PLAYBOOK.md`、`docs/TASTE.md`、`docs/KNOWLEDGE-SENSOR-INSTRUMENT.md`、`docs/AUDIT.md`、`docs/RULE-DELTA.md`（R227）與 `docs/KNOWLEDGE-LINKS.md`（R223，`declare id: 83`）。
- **核心任務與設備適用矩陣**：[核心任務與設備適用矩陣](../tools/test-profile.json)（`status: confirmed`，`checkedVersion: v002`，`device: general`；主力涵蓋 `390×844` 直向觸控、`844×390` 橫向觸控與 `1280×800` 桌面滑鼠／滾輪／鍵盤）。
- **核准設計定案（見 [知識庫](KNOWLEDGE.md)）**：
  - `immersive-object`（`v001` 創作者拍板核准）：全螢幕 `100dvh` 單一攝影棚級實物舞台，主畫面零按鈕、零數值干擾；把玩或閒置時頂列自動淡化隱藏（輕點空白背景、滑鼠移近頂緣或按 `Tab`／`?`／`Esc` 皆可喚回），低頻控制與 `R053` 分享收納於「？」彈窗。
  - `turntable-pedestal`（`v001` 創作者指定「馬上狐（金雕，轉下面的支架）」）：分層機械結構（下層固定八角倒角黑胡桃木底座＋中層 24 顆半速公轉滾珠軸承暗縫＋上層 36 瓣蓮紋滾花鎏金旋轉支架承托祥雲台與馬上狐金雕），橫撥下方轉盤支架或雕像即可帶動實心飛輪滑順旋轉。
  - `real-backdrop-framing`（`v002` 創作者拍板核准）：於「？」選單內建實景背景照片匯入（亦支援拖放與貼上圖片，本機 IndexedDB 儲存零外傳）、24K 火鎏金銅雕實景環境映照、八角底座接觸柔影與即時旋轉落地剪影透明承影桌面，以及「調整構圖」借位縮放鎖定機制，並同步更新全 18 語系說明。
- **不適用項目與依據**：
  - `Siri 捷徑（R035/R038）`：不適用（純視覺物理互動解壓器物，未提供 `.shortcut` 檔案）。
  - `硬法規地區限定（R130/R254）`：不適用（全球通用文創互動作品，首版直接內建完整 18 語系 UI）。

## 預覽編號與評審閉環紀錄

- **目前預覽版號**：`v002`（由 `node tools/prepare-preview.mjs` 產生，`offline.html` 與 `version.js` 同步一致；接入共用已核准母版 `real-backdrop.js` `R230` 升級實景背景光學映照與構圖鎖定）。
- **自動化硬防線實測（全綠）**：
  - `node --test tools/verify.mjs`：**20 / 20 通過**（18 語系、首繪語言防閃 `R233`、離線單檔 MIT 授權與 `#moreApps` 精確白名單 `R110`/`R174`、SW 快取含 `real-backdrop.js` 隔離、GoatCounter 隱私隔離、無孤兒控件）。
  - `node tools/state-test.mjs`：**通過**（驗證 3D 雕塑等值面網格頂點數充足、法線皆為單位向量無 `NaN`、馬四肢與馬背小狐狸尖耳／尖吻／蓬鬆捲尾解剖特徵完整、飛輪角速度單調減速收斂至靜止，以及 40 輪隨機正反撥轉／抓停／背景切回零 `NaN`/`Infinity`）。
  - `node ../webapp-kit/tools/test-profile.mjs . --require-confirmed`：**通過**（`R219 planned v002 general`）。
  - `node ../webapp-kit/tools/stability-lint.mjs . --strict`：**0 error(s), 0 warn(s)**。
  - `node ../webapp-kit/tools/stability-smoke.mjs .`：**8 / 8 gates 全數通過**。
- **獨立唯讀評審團 2.1 審查與增量精修紀錄（R225 / R227 r2 & r4）**：
  - **初審分數**：現況體質總分 **`94 / 100`**｜實物擬真度獨立分 **`95 / 100`**｜**零 P0 / 零 P1**｜全數合規底線 **PASS**。
  - **增量精修（`GS-01`～`GS-03`）**：
    - `GS-01`：`#chrome.is-immersive` 移除 `visibility: hidden`（改以 `opacity: 0; pointer-events: none` 搭配 `#chrome:focus-within` 顯現），完整保留行動端螢幕閱讀器無障礙樹；`dialog` 補上 `clip-path: inset(0 round 18px)` 裁齊捲軸圓角；指標點擊 `#help` 後關閉彈窗自動 `blur()` 恢復沉浸淡出，且點擊彈窗內「撥轉底座／停回正面觀賞角」自動關閉彈窗直接欣賞旋轉。
    - `GS-02`：Canvas 2D 降級路徑改為惰性烘焙粗格連續網格（`voxelStep = 0.042`，全數正面向三角形連續填繪封縫並補繪 24 顆半速滾珠亮點），正常 WebGL 2 路徑零額外開銷。
    - `GS-03`：馬尾末段尖端高度微收（`y = 0.225 -> 0.285`），消除 `90°` 正視角馬胸下方探出之 4px 尾尖小點；並對水平朝上（`N.y > 0.82`）之祥雲踏台與轉盤頂面收斂頂光約 15% 與微增暖金飽和度，呈現溫潤濃郁的 24K 赤金光澤。
  - **R227 r2 增量複驗終審分數（`v001`）**：現況體質總分 **`96 / 100`**｜實物擬真度獨立分 **`97 / 100`**｜**零 P0 / 零 P1 / 零 P2 / 零 P3**｜`GS-01`～`GS-03` 全數 **PASS**。
  - **`v002` 實景背景光學映照融合評審團 2.1 終審（R230）**：現況體質總分 **`96 / 100`**｜實景光學融合獨立分 **`98 / 100`**｜**零 P0 / 零 P1 / 零 P2**（准予直接出廠，並順手採納 `GS-V2-01` `backdrop.isActive()` 縮放倍率保護）。

## 歷史版本

- 首發 `v001`，`history/index.json` 與 `tools/blocked-versions.json` 均為空陣列 `[]`；未來升版時由 `tools/publish.mjs` 自動透過 `tools/history.mjs` 封存已確認之前一正式版並隔離 `localStorage` 前綴。

## 正式站瀏覽統計

- 使用 `taione` 的 GoatCounter，嚴格限定正式站 `/gilt-steed/` 及其 `index.html` 頂層可見頁面單次計數，零第三方腳本，不傳網址參數或操作內容；本機預覽與 `offline.html` 完全不觸發連線。

## 共用測試清單與 GitHub 公開目錄（待 GH 發布員單線發布）

- **18 語系公開名稱**：已完整填妥並通過 `tools/directory-names.json` 驗證（繁中：`馬上狐`、簡中：`马上狐`、英文：`Gilt Fox & Steed` 等 18 語）。
- **公開清單 1 行介紹草稿**：
  - 繁中：`全螢幕 24K 鎏金古銅「馬上狐（馬上福）」旋轉擺件——橫撥下方蓮紋滾珠軸承支架，感受沉甸甸飛輪慣性、流轉金光與細膩軸承嗡鳴。`
  - 英文：`Full-screen 24K fire-gilt bronze Tang steed and perched little fox on a tactile ball-bearing turntable stand with flowing gold reflections.`
- **首發狀態**：依新 App 首發 GH 單線解耦規範，待評審閉環後完成本機 `git commit` 並交由常駐「GH 發布員」建倉、推送、啟用 GitHub Pages 並同步公開目錄。

## 雙端模擬、離線與待實機驗收摘要

- **模擬與本機無頭 Chrome（R221 合規）已驗項目**：
  - `1280×800` 桌機四向雕塑檢視（側面 `0°`、經典 3/4 角 `35°`、正面 `90°`、背面偏斜 `145°`/`-135°`）、`?` 說明彈窗、`390×844` 手機直向（頁首單行 `48px ≤ 56px`、`#help` 五點熱區全命中）、阿拉伯文 `?lang=ar` 首繪 RTL 無閃爍、`844×390` 手機橫向，以及 `file://` 斷網單檔 `offline.html`（`R224`）撥轉／歸位／音效切換全數零錯誤通過。
- **擬真器物對照（R022）**：對照博物館火鎏金銅馬與文創滾珠轉盤銅雕擺件；主畫面零虛擬按鈕，僅於「？」內提供「撥轉底座」「停回正面觀賞角」「軸承旋轉音效」與「全螢幕切換」。
- **待正式站部署後補驗**：GitHub Pages 線上實機（iOS Safari 主畫面／解除實體靜音鍵後軸承音訊體驗、Android Chrome 安裝與全螢幕切換）。

## 2027-01-02 本機修繕預覽｜`R344` 沉浸頂列淡出期間 `#help` 首擊修復與 `R343`/`R345` 四象限回歸測試（待發布放行）
- **修繕內容**：移除 `style.css` 中提前關閉點擊之 `#chrome.is-immersive * { pointer-events: none !important; }`（`prayer-wheel`／`gilt-steed` 同步補齊 `visibility: visible/hidden` `0.36s` 延遲切換），於 `prefers-reduced-motion: reduce` 補上 `transition-delay: 0ms !important;`；於 `app.js` 補齊 `#help` `pointerdown` 取消淡出與畫布點按喚醒 `140ms` 幽靈觸控 `click` 保護窗，執行 `prepare-preview.mjs` 推進預覽版號並重建 `offline.html`。
- **驗證與發布邊界**：通過 `verify`、`state-test`、`test-profile`、`stability-lint --strict`、`stability-smoke` 與 `tools/smoke.mjs` 四象限淡出與真實遮擋反例測試；依 `START-HERE.md` 維護案停發規範僅保留本機 `git commit`，未執行 `git push` 或發布。
