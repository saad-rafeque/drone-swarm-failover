// Docs page: the handover PDF and the project's Markdown documents, rendered in place.
(() => {
  "use strict";
  const DOCS = [
    ["Handover (PDF)", "/docs/HANDOVER.pdf"],
    ["README: start here", "/docs/README.md"],
    ["How it works", "/docs/ARCHITECTURE.md"],
    ["How to run everything", "/docs/RUNBOOK.md"],
    ["Results", "/docs/RESULTS.md"],
    ["Decisions and why", "/docs/DECISIONS.md"],
    ["Known issues and next steps", "/docs/KNOWN_ISSUES.md"],
    ["Project specification", "/docs/SPECIFICATION.md"],
    ["RL training on Kaggle", "/docs/KAGGLE_GUIDE.md"],
    ["Kaggle guide (PDF)", "/docs/KAGGLE_GUIDE.pdf"],
    ["Phase 0 report", "/reports/PHASE_0.md"],
    ["Phase 1 report", "/reports/PHASE_1.md"],
    ["Phase 2 report", "/reports/PHASE_2.md"],
    ["Phase 3 report", "/reports/PHASE_3.md"],
    ["Phase 4 report (not completed)", "/reports/PHASE_4.md"],
    ["Scaling test", "/reports/SCALING.md"],
  ];
  const list = document.getElementById("doclist"), view = document.getElementById("docview");
  let request = 0;
  async function show([title, url]) {
    const id = ++request;
    list.querySelectorAll("a").forEach((a) => a.setAttribute("aria-current", String(a.dataset.url === url)));
    history.replaceState(null, "", "#" + encodeURIComponent(url));
    try {
      const response = await fetch(url, { mode: "same-origin", redirect: "error" });
      if (!response.ok) throw new Error();
      const page = renderMarkdown(await response.text(), url.slice(0, url.lastIndexOf("/") + 1));
      if (id === request) view.replaceChildren(page);
    } catch {
      if (id === request) {
        const message = document.createElement("p");
        message.className = "hint";
        message.textContent = title + " could not be loaded.";
        view.replaceChildren(message);
      }
    }
  }

  for (const entry of DOCS) {
    const [title, url] = entry;
    const link = document.createElement("a");
    link.textContent = title;
    link.dataset.url = url;
    if (url.endsWith(".pdf")) {
      link.href = url;
      link.target = "_blank";
      link.rel = "noopener noreferrer";
    } else {
      link.href = "#" + encodeURIComponent(url);
      link.addEventListener("click", (event) => { event.preventDefault(); show(entry); });
    }
    const item = document.createElement("li");
    item.append(link);
    list.append(item);
  }
  let initial;
  try {
    const path = decodeURIComponent(location.hash.slice(1));
    initial = DOCS.find(([, url]) => url === path);
  } catch { /* A malformed bookmark opens the README. */ }
  if (initial && initial[1].endsWith(".pdf")) {
    // Keep bookmarked PDFs accessible without opening an unsolicited window.
    const link = list.querySelectorAll("a")[DOCS.indexOf(initial)].cloneNode(true);
    view.replaceChildren(link);
  } else {
    show(initial || DOCS[1]);
  }
})();
