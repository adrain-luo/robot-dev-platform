// 98-stale-page.js —— 服务端页面更新了、这个页面还是旧的：顶部提示刷新
// 页面加载时服务端把前端版本号写在 <meta name="rdp-build">；之后每 10 s 问一次 /api/version，
// 不一样（同步了新代码，或换了服务）就亮横幅。不自动刷新：可能正在跑工作流 / 拖着手。

const STALE_CHECK_MS = 10000;
const PAGE_BUILD = document.querySelector('meta[name="rdp-build"]')?.content || "";

function staleBanner(serverBuild) {
  let el = $("stale-banner");
  if (!el) {
    el = document.createElement("div");
    el.id = "stale-banner";
    el.setAttribute("role", "alert");
    const text = document.createElement("span");
    text.id = "stale-banner-text";
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = "刷新页面";
    btn.addEventListener("click", () => window.location.reload());
    el.append(text, btn);
    document.body.appendChild(el);
  }
  $("stale-banner-text").textContent =
    `服务端页面已更新（${PAGE_BUILD} → ${serverBuild}），这个页面还是旧的：手停稳后刷新再操作，否则用的是旧功能`;
}

async function staleCheck() {
  if (!PAGE_BUILD) return;
  try {
    const res = await fetch("/api/version", { cache: "no-store" });
    const d = await res.json();
    if (d?.build && d.build !== PAGE_BUILD) staleBanner(d.build);
  } catch (e) {
    /* 服务重启中 / 断线：下一轮再问 */
  }
}

if (PAGE_BUILD) setInterval(staleCheck, STALE_CHECK_MS);
