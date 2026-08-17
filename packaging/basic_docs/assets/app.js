(() => {
  "use strict";

  const page = document.body.dataset.page || "main";
  const classPages = ["classes", "class", "members"];

  const isActive = (name) => {
    if (name === "classes") return classPages.includes(page);
    return page === name;
  };

  const header = document.querySelector("#site-header");
  if (header) {
    header.innerHTML = `
      <a class="skip-link" href="#doc-content">跳到正文</a>
      <header class="site-head">
        <div class="masthead">
          <a class="wordmark" href="index.html">
            <span class="dm-logo" aria-hidden="true">DM</span>
            <span class="product-title">DM Gripper SDK APIs <span class="product-version">0.1.4</span></span>
          </a>
          <label class="version-control">Version:
            <select aria-label="API version"><option selected>v0.1.4</option></select>
          </label>
        </div>
        <nav class="tabbar" aria-label="主导航">
          <div class="tabs">
            <a class="tab${isActive("main") ? " active" : ""}" href="index.html">Main Page</a>
            <div class="nav-drop${isActive("modules") ? " active" : ""}">
              <button class="drop-trigger" type="button" aria-expanded="false">Modules</button>
              <div class="drop-menu">
                <a href="namespaces.html">Module List</a>
                <a href="namespaces.html#module-members">Module Members</a>
              </div>
            </div>
            <div class="nav-drop${isActive("classes") ? " active" : ""}">
              <button class="drop-trigger" type="button" aria-expanded="false">Classes</button>
              <div class="drop-menu">
                <a href="annotated.html">Class List</a>
                <a href="classdm__gripper_1_1Gripper.html">Class Reference</a>
                <a href="functions.html">Class Members</a>
              </div>
            </div>
            <div class="nav-drop${isActive("files") ? " active" : ""}">
              <button class="drop-trigger" type="button" aria-expanded="false">Files</button>
              <div class="drop-menu">
                <a href="files.html">File List</a>
                <a href="files.html#package-data">Package Data</a>
              </div>
            </div>
            <a class="tab${isActive("examples") ? " active" : ""}" href="examples.html">Examples</a>
          </div>
          <div class="search-box">
            <span class="search-icon" aria-hidden="true"></span>
            <label class="sr-only" for="doc-search">Search</label>
            <input id="doc-search" type="search" autocomplete="off" placeholder="Search">
            <button class="search-clear" id="search-clear" type="button">Clear</button>
            <div class="search-results" id="search-results" role="listbox"></div>
          </div>
        </nav>
      </header>`;
  }

  const footer = document.querySelector("#site-footer");
  if (footer) {
    footer.innerHTML = "Generated for DM Gripper SDK 0.1.4 · Offline API Reference";
  }

  const searchEntries = [
    { kind: "P", title: "DM Gripper SDK", desc: "主页与快速开始", url: "index.html", terms: "main install quick start compatibility" },
    { kind: "N", title: "dm_gripper", desc: "公开 Python 模块", url: "namespaces.html#dm-gripper", terms: "module namespace package" },
    { kind: "N", title: "dm_motor", desc: "内部电机通信模块", url: "namespaces.html#dm-motor", terms: "internal motor usb canfd" },
    { kind: "C", title: "Gripper", desc: "夹爪高层控制类", url: "classdm__gripper_1_1Gripper.html", terms: "class dm_gripper" },
    { kind: "F", title: "Gripper(...)", desc: "构造函数与适配器参数", url: "classdm__gripper_1_1Gripper.html#constructor", terms: "init can_id mst_id adapter_sn calib_path friction_path auto_enable" },
    { kind: "F", title: "set_position()", desc: "位置与限力位置控制", url: "classdm__gripper_1_1Gripper.html#set-position", terms: "percent force_limit speed hybrid opening close" },
    { kind: "F", title: "set_torque()", desc: "恒力矩控制", url: "classdm__gripper_1_1Gripper.html#set-torque", terms: "torque force nm" },
    { kind: "F", title: "stop()", desc: "停止并保持当前位置", url: "classdm__gripper_1_1Gripper.html#stop", terms: "hold stop" },
    { kind: "F", title: "get_state()", desc: "读取夹爪状态", url: "classdm__gripper_1_1Gripper.html#get-state", terms: "position velocity mode error temperature state" },
    { kind: "F", title: "wait_until_reached()", desc: "等待位置轨迹完成", url: "classdm__gripper_1_1Gripper.html#wait-until-reached", terms: "timeout bool wait traj done" },
    { kind: "F", title: "calibrate()", desc: "交互式重新标定", url: "classdm__gripper_1_1Gripper.html#calibrate", terms: "calibration zero mechanical limit" },
    { kind: "F", title: "close()", desc: "禁用电机并关闭连接", url: "classdm__gripper_1_1Gripper.html#close", terms: "disable usb connection lifecycle" },
    { kind: "D", title: "calibration.json", desc: "内置机械标定", url: "files.html#calibration", terms: "angle close open stroke mm" },
    { kind: "D", title: "friction.json", desc: "内置摩擦模型", url: "files.html#friction", terms: "lugre friction model" },
    { kind: "E", title: "01_position_control.py", desc: "位置控制示例", url: "examples.html#position-control", terms: "example position wait" },
    { kind: "E", title: "02_force_limited_grip.py", desc: "限力夹持示例", url: "examples.html#force-limited", terms: "example force limit grip" },
    { kind: "E", title: "03_monitor_state.py", desc: "状态监控示例", url: "examples.html#monitor-state", terms: "example state monitor" },
    { kind: "E", title: "04_torque_control.py", desc: "恒力矩示例", url: "examples.html#torque-control", terms: "example torque stop finally" },
    { kind: "E", title: "05_keyboard_position_control.py", desc: "键盘模拟 3D 鼠标纯位置开合", url: "examples.html#keyboard-position", terms: "example keyboard spacemouse open close position" }
  ];

  const searchInput = document.querySelector("#doc-search");
  const searchResults = document.querySelector("#search-results");
  const searchClear = document.querySelector("#search-clear");
  let currentResults = [];
  let selected = 0;

  const normalize = (value) => value.toLocaleLowerCase().replace(/[()_.-]/g, " ");

  function renderSearch() {
    const query = normalize(searchInput.value.trim());
    searchClear.style.display = query ? "block" : "none";
    if (!query) {
      searchResults.classList.remove("open");
      searchResults.innerHTML = "";
      return;
    }

    currentResults = searchEntries.filter((entry) =>
      normalize(`${entry.title} ${entry.desc} ${entry.terms}`).includes(query)
    );
    selected = Math.min(selected, Math.max(currentResults.length - 1, 0));
    searchResults.innerHTML = currentResults.length
      ? currentResults.map((entry, index) => `
          <a class="search-result${index === selected ? " selected" : ""}" href="${entry.url}" role="option" aria-selected="${index === selected}">
            <span class="result-kind">${entry.kind}</span>
            <span class="result-text"><strong>${entry.title}</strong><small>${entry.desc}</small></span>
          </a>`).join("")
      : '<div class="search-empty">No matches</div>';
    searchResults.classList.add("open");
  }

  searchInput?.addEventListener("input", () => { selected = 0; renderSearch(); });
  searchInput?.addEventListener("keydown", (event) => {
    if (event.key === "ArrowDown" && currentResults.length) {
      event.preventDefault();
      selected = (selected + 1) % currentResults.length;
      renderSearch();
    } else if (event.key === "ArrowUp" && currentResults.length) {
      event.preventDefault();
      selected = (selected - 1 + currentResults.length) % currentResults.length;
      renderSearch();
    } else if (event.key === "Enter" && currentResults[selected]) {
      window.location.href = currentResults[selected].url;
    } else if (event.key === "Escape") {
      searchInput.value = "";
      renderSearch();
      searchInput.blur();
    }
  });
  searchClear?.addEventListener("click", () => {
    searchInput.value = "";
    renderSearch();
    searchInput.focus();
  });
  document.addEventListener("click", (event) => {
    if (!event.target.closest(".search-box")) searchResults?.classList.remove("open");
  });
  document.addEventListener("keydown", (event) => {
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "k") {
      event.preventDefault();
      searchInput?.focus();
    }
  });

  document.querySelectorAll(".drop-trigger").forEach((button) => {
    button.addEventListener("click", () => {
      const parent = button.closest(".nav-drop");
      const nextOpen = !parent.classList.contains("open");
      document.querySelectorAll(".nav-drop.open").forEach((item) => item.classList.remove("open"));
      parent.classList.toggle("open", nextOpen);
      button.setAttribute("aria-expanded", String(nextOpen));
    });
  });

  document.querySelectorAll(".copy-code").forEach((button) => {
    button.addEventListener("click", async () => {
      const code = button.closest(".codebox").querySelector("code").textContent;
      try {
        await navigator.clipboard.writeText(code);
        button.textContent = "Copied";
      } catch (_) {
        const selection = window.getSelection();
        const range = document.createRange();
        range.selectNodeContents(button.closest(".codebox").querySelector("code"));
        selection.removeAllRanges();
        selection.addRange(range);
        button.textContent = "Selected";
      }
      window.setTimeout(() => { button.textContent = "Copy"; }, 1200);
    });
  });
})();
