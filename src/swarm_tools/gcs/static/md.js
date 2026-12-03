// Markdown for the local documentation and reports. All source text stays in DOM text nodes.
"use strict";
window.renderMarkdown = (src, base = "") => {
  const element = (tag, ...children) => {
    const node = document.createElement(tag);
    node.append(...children);
    return node;
  };

  function resource(raw, image) {
    if (/[\u0000-\u0020\\]/.test(raw) || raw.startsWith("//")) return null;
    const path = /^(reports|docs)\//.test(raw) ? "/" + raw : raw;
    try {
      const url = new URL(path, raw.startsWith("#") ? location.href : new URL(base || location.href, location.href));
      if (!["http:", "https:"].includes(url.protocol) || url.username || url.password) return null;
      if (image && url.origin !== location.origin) return null;
      return url;
    } catch { return null; }
  }

  function inline(text) {
    const fragment = document.createDocumentFragment();
    const tokens = /(!?)\[([^\]]*)\]\(([^)\s]+)\)|`([^`]+)`|\*\*([^*]+)\*\*|\*([^*\s][^*]*)\*/g;
    let pos = 0;
    for (const match of text.matchAll(tokens)) {
      const [whole, image, label, raw, code, strong, emphasis] = match;
      fragment.append(text.slice(pos, match.index));
      if (raw !== undefined) {
        const url = resource(raw, image);
        if (!url) fragment.append(label);
        else if (image) {
          const img = element("img");
          img.src = url.href;
          img.alt = label;
          fragment.append(img);
        } else {
          const link = element("a", label);
          link.href = url.href;
          if (url.origin !== location.origin) {
            link.target = "_blank";
            link.rel = "noopener noreferrer";
          }
          fragment.append(link);
        }
      } else if (code !== undefined) fragment.append(element("code", code));
      else if (strong !== undefined) fragment.append(element("strong", strong));
      else fragment.append(element("em", emphasis));
      pos = match.index + whole.length;
    }
    fragment.append(text.slice(pos));
    return fragment;
  }

  const lines = src.replace(/\r/g, "").split("\n");
  const out = document.createDocumentFragment();
  const fence = /^`{3}/;
  const listItem = /^\s*(?:[-*]|\d+\.)\s+/;
  const tableRow = (line, tag) => element("tr", ...line.replace(/^\||\|$/g, "")
    .split("|").map((cell) => element(tag, inline(cell.trim()))));
  let i = 0;
  while (i < lines.length) {
    const line = lines[i++];
    if (!line.trim()) continue;
    if (fence.test(line)) {
      const buf = [];
      while (i < lines.length && !fence.test(lines[i])) buf.push(lines[i++]);
      i++;
      out.append(element("pre", element("code", buf.join("\n"))));
      continue;
    }
    const heading = line.match(/^(#{1,4})\s+(.*)$/);
    if (heading) { out.append(element("h" + (heading[1].length + 1), inline(heading[2]))); continue; }
    if (/^\|/.test(line) && i < lines.length && /^\|?\s*:?-{3,}/.test(lines[i])) {
      i++;
      const body = element("tbody");
      while (i < lines.length && /^\|/.test(lines[i])) body.append(tableRow(lines[i++], "td"));
      const wrapper = element("div", element("table", element("thead", tableRow(line, "th")), body));
      wrapper.className = "tbl";
      out.append(wrapper);
      continue;
    }
    if (listItem.test(line)) {
      const list = element(/^\s*\d+\./.test(line) ? "ol" : "ul");
      let item = line;
      for (;;) {
        let value = item.replace(listItem, "");
        while (i < lines.length && /^\s{2,}\S/.test(lines[i]) && !listItem.test(lines[i])) {
          value += " " + lines[i++].trim();
        }
        list.append(element("li", inline(value)));
        if (i >= lines.length || !listItem.test(lines[i])) break;
        item = lines[i++];
      }
      out.append(list);
      continue;
    }
    if (/^>/.test(line)) {
      const quote = [line.replace(/^>\s?/, "")];
      while (i < lines.length && /^>/.test(lines[i])) quote.push(lines[i++].replace(/^>\s?/, ""));
      out.append(element("blockquote", element("p", inline(quote.join(" ")))));
      continue;
    }
    const para = [line];
    while (i < lines.length && lines[i].trim() && !/^(#|`{3}|\||>)/.test(lines[i]) && !listItem.test(lines[i])) {
      para.push(lines[i++]);
    }
    out.append(element("p", inline(para.join(" "))));
  }
  return out;
};
