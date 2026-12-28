import { themes as prismThemes } from 'prism-react-renderer';
import type { Config } from '@docusaurus/types';
import type * as Preset from '@docusaurus/preset-classic';

// This runs in Node.js - Don't use client-side code here (browser APIs, JSX...)
const config: Config = {
  title: 'refx',
  tagline: 'Compile-time safe C++ library for accurate coordinate transformations and navigation in mobile robotics.',
  favicon: 'img/favicon.svg',

  // Future flags, see https://docusaurus.io/docs/api/docusaurus-config#future
  future: {
    v4: true, // Improve compatibility with the upcoming Docusaurus v4
  },

  // Served by GitHub Pages from this repository
  url: 'https://mosaico-labs.github.io',
  baseUrl: '/refx/',

  organizationName: 'mosaico-labs',
  projectName: 'refx',

  onBrokenLinks: 'throw',

  i18n: {
    defaultLocale: 'en',
    locales: ['en'],
  },

  stylesheets: [
    {
      href: 'https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@400;700&display=swap',
      type: 'text/css',
    },
    {
      href: 'https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@300;400;500;600;700&display=swap',
      type: 'text/css',
    },
    {
      href: 'https://fonts.googleapis.com/css2?family=Noto+Sans:wght@300;400;500;600;700&display=swap',
      type: 'text/css',
    },
  ],

  // Also emits a raw .md for every page, used by the "Markdown" button on each doc
  plugins: [[
    'docusaurus-plugin-llms',
    {
      generateLLMsTxt: true,
      generateLLMsFullTxt: true,
      // llms.txt links to a Markdown copy of each page (served next to the HTML), with its description
      generateMarkdownFiles: true,
      excludeImports: true,
      // The hub is a grid of cards linking to the other pages: nothing to read for an LLM
      ignoreFiles: ['hub.mdx'],
      // Same order as the sidebar: first steps, Learn, API Reference
      includeOrder: [
        'hello.md',
        'getting_started.md',
        'short_doc.md',
        'learn/positions_and_vectors.md',
        'learn/rotations.md',
        'learn/poses.md',
        'learn/changing_convention.md',
        'learn/global_and_local.md',
        'learn/custom_frames.md',
        'learn/custom_labels.md',
        'learn/frame_instances.md',
        'learn/earth_models.md',
        'learn/eigen.md',
        'learn/compile_errors.md',
        'learn/imu_compensation.md',
        'learn/sensor_to_global.md',
        'full_doc/frames_h.md',
        'full_doc/builtin_frames.md',
        'full_doc/geometry_h.md',
        'full_doc/rotations_h.md',
        'full_doc/transformation_h.md',
        'full_doc/transformations_h.md',
        'full_doc/models_h.md',
        'full_doc/math_h.md',
      ],
      rootContent: [
        'refx is a header-only C++17 library: every vector, position, rotation and pose carries its coordinate frame in its type, so mixing frames does not compile.',
        '',
        'The pages are listed in reading order: Overview, Getting Started and Core Concepts first; then the Learn guides (learn/, one task per page, with code and output); then the API Reference (full_doc/, one page per header).',
        'Each link points to the Markdown source of the page. The code of every example is compiled and run in CI (test/doc_test_code in the repository).',
      ].join('\n'),
    }
  ]],

  presets: [
    [
      'classic',
      {
        docs: {
          sidebarPath: './sidebars.ts',
          routeBasePath: '/',
          breadcrumbs: false,
        },
        blog: false,
        theme: {
          customCss: './src/css/custom.css',
        },
      } satisfies Preset.Options,
    ],
  ],

  markdown: {
    hooks: {
      onBrokenMarkdownLinks: 'warn',
    },
  },

  themeConfig: {
    colorMode: {
      defaultMode: 'dark',
      disableSwitch: true,
      respectPrefersColorScheme: false,
    },
    navbar: {
      title: 'refx',
      logo: {
        alt: 'refx',
        src: 'img/favicon.svg',
      },
      items: [
        {
          href: 'https://github.com/mosaico-labs/refx',
          label: 'GitHub',
          position: 'right',
        },
      ],
    },
    footer: {
      style: 'dark',
      links: [
        {
          items: [
            { label: 'Mosaico', href: 'https://mosaico.dev' },
            { label: 'llms.txt', href: 'pathname:///refx/llms.txt' },
            { label: 'llms-full.txt', href: 'pathname:///refx/llms-full.txt' },
          ],
        },
      ],
      copyright: `© ${new Date().getFullYear()} Dilica S.r.l.`,
    },
    prism: {
      additionalLanguages: ['bash', 'cmake', 'diff'],
      theme: prismThemes.palenight,
      darkTheme: prismThemes.vsDark,
    },
  } satisfies Preset.ThemeConfig,
};

export default config;
