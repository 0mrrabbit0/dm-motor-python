(() => {
  "use strict";

  const SEARCH_INDEX = [
    {kind:"P", title:"快速开始", href:"index.html#quick-start", summary:"安装 SDK 并完成第一次位置控制", keys:"install quick start position"},
    {kind:"G", title:"Conda GPU 一键安装", href:"configuration.html#tactile-runtime", summary:"dm_xense、CUDA 12.9、cuDNN 9.14 与 XenseSDK", keys:"install xensesdk nvidia cuda cudnn gpu conda"},
    {kind:"C", title:"Gripper", href:"api-gripper.html#gripper", summary:"夹爪位置、转矩与视触觉控制入口", keys:"dm_gripper class"},
    {kind:"T", title:"HardwareConfig", href:"api-types.html#hardware-config", summary:"选择机构、HAL 电机与触觉驱动", keys:"hardware mechanism rack pinion lead screw hal motor tactile driver"},
    {kind:"G", title:"HAL 与硬件驱动", href:"configuration.html#hardware-hal", summary:"硬件接口、达妙和 Xense 驱动", keys:"hal interface driver damiao xense vendor"},
    {kind:"F", title:"Gripper.set_position", href:"api-gripper.html#set-position", summary:"移动到 0–100% 开口位置", keys:"position speed force_limit"},
    {kind:"F", title:"Gripper.set_torque", href:"api-gripper.html#set-torque", summary:"设置恒定电机转矩", keys:"torque nm"},
    {kind:"F", title:"Gripper.get_state", href:"api-gripper.html#get-state", summary:"读取位置、转矩、速度与故障状态", keys:"state position torque error temperature"},
    {kind:"F", title:"Gripper.wait_until_reached", href:"api-gripper.html#wait-until-reached", summary:"等待位置轨迹完成", keys:"wait timeout trajectory"},
    {kind:"F", title:"Gripper.connect_tactile", href:"api-tactile.html#connect-tactile", summary:"通过所选驱动连接并校验左右触觉传感器", keys:"tactile adapter sensor id config xense"},
    {kind:"F", title:"Gripper.grasp_force", href:"api-tactile.html#grasp-force", summary:"未知宽度连续视触觉恒力抓取", keys:"force admittance grasp slip unknown width"},
    {kind:"F", title:"Gripper.set_grasp_force", href:"api-tactile.html#set-grasp-force", summary:"不中断控制地修改每指目标力", keys:"update target force dynamic"},
    {kind:"F", title:"Gripper.get_force_state", href:"api-tactile.html#get-force-state", summary:"获取直接力控实时状态", keys:"state force opening speed slip"},
    {kind:"F", title:"Gripper.release_force", href:"api-tactile.html#release-force", summary:"卸载触觉力并安全张开夹爪", keys:"release open"},
    {kind:"F", title:"Gripper.stop_tactile", href:"api-tactile.html#stop-tactile", summary:"停止力控并保持当前位置", keys:"stop hold"},
    {kind:"F", title:"Gripper.disconnect_tactile", href:"api-tactile.html#disconnect-tactile", summary:"停止控制并释放触觉设备", keys:"disconnect close tactile adapter"},
    {kind:"T", title:"ForceGraspResult", href:"api-types.html#force-grasp-result", summary:"首次恒力获取结果", keys:"success reason force contact cycle"},
    {kind:"T", title:"TactileControlState", href:"api-types.html#tactile-control-state", summary:"连续力控状态快照", keys:"force opening torque slip fault lifecycle"},
    {kind:"E", title:"TactileControlErrorCode", href:"api-types.html#error-codes", summary:"视触觉控制错误码", keys:"error timeout mismatch fault uncalibrated"},
    {kind:"D", title:"DirectForceControllerConfig", href:"configuration.html#direct-force", summary:"连续变阻尼导纳控制参数", keys:"admittance damping speed torque slip"},
    {kind:"E", title:"连续恒力抓取", href:"examples.html#force-grasp", summary:"示例 07", keys:"example direct tactile force grasp"},
    {kind:"E", title:"动态修改目标力", href:"examples.html#dynamic-target", summary:"示例 08", keys:"example keyboard target update"},
    {kind:"E", title:"镊子开合", href:"examples.html#tweezer", summary:"示例 09", keys:"example tweezer open close"}
  ];

  const PAGE_META = {
    "index.html": {page:"main", title:"DM Gripper SDK"},
    "configuration.html": {page:"guides", title:"环境与配置"},
    "examples.html": {page:"examples", title:"示例程序"},
    "api-gripper.html": {page:"api", title:"Gripper Class Reference"},
    "api-tactile.html": {page:"api", title:"视触觉恒力控制 API"},
    "api-types.html": {page:"api", title:"结果、状态与错误类型"}
  };

  const currentFile = location.pathname.split("/").pop() || "index.html";
  const currentPage = PAGE_META[currentFile] || PAGE_META["index.html"];

  function active(name) {
    return currentPage.page === name ? " active" : "";
  }

  function restoreLegacyShell() {
    document.body.dataset.page = currentPage.page;
    const header = document.querySelector(".site-header");
    if (header) {
      header.className = "site-head";
      header.removeAttribute("style");
      header.innerHTML = `
        <a class="skip-link" href="#doc-content">跳到正文</a>
        <div class="masthead">
          <a class="wordmark" href="index.html">
            <span class="dm-logo" aria-hidden="true">DM</span>
            <span class="product-title">DM Gripper SDK APIs <span class="product-version">0.2.1</span></span>
          </a>
          <label class="version-control">Version:
            <select aria-label="API version"><option selected>v0.2.1</option></select>
          </label>
        </div>
        <nav class="tabbar" aria-label="主导航">
          <div class="tabs">
            <a class="tab${active("main")}" href="index.html">Main Page</a>
            <div class="nav-drop${active("guides")}">
              <button class="drop-trigger" type="button" aria-expanded="false">Guides</button>
              <div class="drop-menu"><a href="configuration.html">Environment &amp; Configuration</a></div>
            </div>
            <div class="nav-drop${active("api")}">
              <button class="drop-trigger" type="button" aria-expanded="false">API</button>
              <div class="drop-menu">
                <a href="api-gripper.html">Gripper Class</a>
                <a href="api-tactile.html">Tactile Force Control</a>
                <a href="api-types.html">Results, States &amp; Errors</a>
              </div>
            </div>
            <a class="tab${active("examples")}" href="examples.html">Examples</a>
          </div>
          <div class="search-box">
            <span class="search-icon" aria-hidden="true"></span>
            <label class="sr-only" for="doc-search">Search</label>
            <input id="doc-search" type="search" autocomplete="off" placeholder="Search">
            <button class="search-clear" id="search-clear" type="button">Clear</button>
            <div class="search-results" id="search-results" role="listbox"></div>
          </div>
        </nav>`;
    }

    const shell = document.querySelector(".doc-shell");
    const main = shell?.querySelector(".doc-main");
    const article = main?.querySelector(".article");
    const heading = article?.querySelector("h1");
    shell?.querySelector(".side-nav")?.remove();
    shell?.querySelector(".page-toc")?.remove();
    if (shell) shell.className = "legacy-doc-shell";
    if (main) {
      main.className = "contents";
      main.id = "doc-content";
    }
    if (article) article.className = "legacy-article";

    article?.querySelector(".eyebrow")?.remove();
    if (heading && shell) {
      const title = document.createElement("div");
      title.className = "page-title";
      title.innerHTML = `<h1>${heading.innerHTML}</h1><span class="page-jumps">DM Gripper SDK 0.2.1</span>`;
      heading.remove();
      if (currentPage.page !== "main" && header) {
        const crumbs = document.createElement("div");
        crumbs.className = "crumbbar";
        crumbs.innerHTML = `<a href="index.html">DM Gripper SDK</a><span>${currentPage.title}</span>`;
        header.after(crumbs);
        crumbs.after(title);
      } else {
        header?.after(title);
      }
    }

    article?.querySelector(".lead")?.classList.add("brief");
    document.querySelectorAll(".code-block").forEach((block) => {
      block.classList.add("codebox");
      const label = block.querySelector(".code-label");
      const button = block.querySelector(".copy-code");
      if (label) {
        const head = document.createElement("div");
        const text = document.createElement("span");
        head.className = "codebox-head";
        text.textContent = label.textContent;
        head.append(text);
        if (button) head.append(button);
        label.replaceWith(head);
      }
    });
    document.querySelectorAll(".callout").forEach((notice) => notice.classList.add("notice"));
    document.querySelectorAll(".field-table, .param-table").forEach((table) => table.classList.add("doc-table"));
    document.querySelectorAll(".api-member").forEach((member) => member.classList.add("memdoc"));

    const footer = article?.querySelector(".doc-footer");
    if (footer && shell) {
      footer.className = "site-footer";
      footer.id = "site-footer";
      shell.after(footer);
    }
  }

  function normalize(value) {
    return value.toLocaleLowerCase().replace(/[()_.-]/g, " ").trim();
  }

  function setupSearch() {
    const input = document.querySelector("#doc-search");
    const results = document.querySelector("#search-results");
    const clear = document.querySelector("#search-clear");
    if (!input || !results || !clear) return;
    let matches = [];
    let selected = 0;

    function render() {
      const terms = normalize(input.value).split(/\s+/).filter(Boolean);
      clear.style.display = terms.length ? "block" : "none";
      if (!terms.length) {
        results.classList.remove("open");
        results.innerHTML = "";
        return;
      }
      matches = SEARCH_INDEX.filter((entry) => {
        const text = normalize(`${entry.title} ${entry.summary} ${entry.keys}`);
        return terms.every((term) => text.includes(term));
      }).slice(0, 10);
      selected = Math.min(selected, Math.max(matches.length - 1, 0));
      results.innerHTML = matches.length
        ? matches.map((entry, index) => `
            <a class="search-result${index === selected ? " selected" : ""}" href="${entry.href}" role="option" aria-selected="${index === selected}">
              <span class="result-kind">${entry.kind}</span>
              <span class="result-text"><strong>${entry.title}</strong><small>${entry.summary}</small></span>
            </a>`).join("")
        : '<div class="search-empty">No matches</div>';
      results.classList.add("open");
    }

    input.addEventListener("input", () => { selected = 0; render(); });
    input.addEventListener("keydown", (event) => {
      if (event.key === "ArrowDown" && matches.length) {
        event.preventDefault();
        selected = (selected + 1) % matches.length;
        render();
      } else if (event.key === "ArrowUp" && matches.length) {
        event.preventDefault();
        selected = (selected - 1 + matches.length) % matches.length;
        render();
      } else if (event.key === "Enter" && matches[selected]) {
        location.href = matches[selected].href;
      } else if (event.key === "Escape") {
        input.value = "";
        render();
        input.blur();
      }
    });
    clear.addEventListener("click", () => {
      input.value = "";
      render();
      input.focus();
    });
    document.addEventListener("click", (event) => {
      if (!event.target.closest(".search-box")) results.classList.remove("open");
    });
    document.addEventListener("keydown", (event) => {
      if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "k") {
        event.preventDefault();
        input.focus();
      }
    });
  }

  function setupDropdowns() {
    document.querySelectorAll(".drop-trigger").forEach((button) => {
      button.addEventListener("click", () => {
        const parent = button.closest(".nav-drop");
        const open = !parent.classList.contains("open");
        document.querySelectorAll(".nav-drop.open").forEach((item) => item.classList.remove("open"));
        parent.classList.toggle("open", open);
        button.setAttribute("aria-expanded", String(open));
      });
    });
  }

  function setupCopy() {
    document.querySelectorAll(".codebox").forEach((block) => {
      const button = block.querySelector(".copy-code");
      const code = block.querySelector("code");
      if (!button || !code) return;
      button.addEventListener("click", async () => {
        const original = button.textContent;
        try {
          await navigator.clipboard.writeText(code.textContent);
          button.textContent = "Copied";
        } catch (_) {
          const selection = window.getSelection();
          const range = document.createRange();
          range.selectNodeContents(code);
          selection.removeAllRanges();
          selection.addRange(range);
          button.textContent = "Selected";
        }
        window.setTimeout(() => { button.textContent = original; }, 1200);
      });
    });
  }

  document.addEventListener("DOMContentLoaded", () => {
    restoreLegacyShell();
    setupSearch();
    setupDropdowns();
    setupCopy();
  });
})();
