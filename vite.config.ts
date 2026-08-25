import { defineConfig } from "vite";

export default defineConfig({
  build: {
    lib: {
      entry: "src/robotics/index.ts",
      formats: ["es"]
    }
  }
});
