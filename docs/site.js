const header = document.querySelector(".site-header");
const menu = document.querySelector(".menu-toggle");
const nav = document.querySelector("#site-nav");
const navLinks = [...nav.querySelectorAll("a")];

function setMenu(open) {
  menu.setAttribute("aria-expanded", String(open));
  menu.querySelector("span").textContent = open ? "−" : "+";
  nav.toggleAttribute("data-collapsed", !open);
}

header.dataset.enhanced = "";
menu.hidden = false;
setMenu(false);
menu.addEventListener("click", () => setMenu(menu.getAttribute("aria-expanded") === "false"));
nav.addEventListener("click", (event) => {
  if (event.target.closest("a")) setMenu(false);
});
header.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && menu.getAttribute("aria-expanded") === "true") {
    setMenu(false);
    menu.focus();
  }
});

if ("IntersectionObserver" in window) {
  const activeSections = new IntersectionObserver((entries) => {
    const visible = entries.find((entry) => entry.isIntersecting);
    for (const link of navLinks) {
      if (visible && link.hash === "#" + visible.target.id) {
        link.setAttribute("aria-current", "location");
      } else if (visible || entries.some((entry) => link.hash === "#" + entry.target.id)) {
        link.removeAttribute("aria-current");
      }
    }
  }, { rootMargin: "-20% 0px -60% 0px" });
  for (const link of navLinks) activeSections.observe(document.getElementById(link.hash.slice(1)));
}

const lightbox = document.querySelector("#lightbox");
if (typeof lightbox.showModal === "function") {
  const enlarged = lightbox.querySelector("img");
  for (const link of document.querySelectorAll("a.zoom")) {
    link.addEventListener("click", (event) => {
      if (event.metaKey || event.ctrlKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      enlarged.src = link.href;
      enlarged.alt = link.querySelector("img")?.alt ?? link.dataset.alt ?? "";
      lightbox.showModal();
    });
  }
  lightbox.addEventListener("click", (event) => {
    if (event.target === lightbox) lightbox.close();
  });
  lightbox.addEventListener("close", () => enlarged.removeAttribute("src"));
}

const strokeDemo = document.querySelector("[data-stroke-demo]");
const replayStroke = strokeDemo.querySelector("[data-replay-stroke]");
const motionPreference = window.matchMedia("(prefers-reduced-motion: reduce)");

function updateMotionControls() {
  replayStroke.hidden = motionPreference.matches;
  if (motionPreference.matches) strokeDemo.classList.remove("is-replaying");
}

updateMotionControls();
motionPreference.addEventListener("change", updateMotionControls);
replayStroke.addEventListener("click", () => {
  strokeDemo.classList.remove("is-replaying");
  void strokeDemo.offsetWidth;
  strokeDemo.classList.add("is-replaying");
});

strokeDemo.querySelector("li:last-child .stroke-ink").addEventListener("animationend", () => {
  strokeDemo.classList.remove("is-replaying");
});
