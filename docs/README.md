# EE871-E2 Documentation

Use the maintained guides below for development and integration. Hardware
results live in one validation matrix, with exact firmware versions and limits.

## Maintained guides

| Document | Purpose |
| --- | --- |
| [Library README](../README.md) | Installation, API usage, lifecycle, timing budgets, and retry policy. |
| [Changelog](../CHANGELOG.md) | Release history and migration notes. |
| [Protocol and register map](EE871_E2_Protocol_and_Register_Map.md) | E2 electrical/timing requirements, transactions, and EE871 registers. |
| [ESP-IDF guide](IDF_PORT.md) | Native component integration, GPIO adapter, example setup, and build commands. |
| [HIL runner guide](EE871_E2_HIL_RUNNER.md) | Reproducible serial checks, soak/discriminator tools, and verdict rules. |
| [Validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md) | Software checks, retained hardware evidence, and untested scenarios. |
| [Contributing](../CONTRIBUTING.md) | Development and validation workflow. |

## Vendor references

The five original wired-E2 PDFs are available locally in `docs/`.
The links below open the same files on GitHub. The protocol guide above
summarizes the device behavior.

| Source | Purpose |
| --- | --- |
| [E2 interface specification v4.1](https://github.com/janhavelka/EE871-E2/blob/main/docs/E2_interface_specification_v4_1.pdf) | Generic physical layer, framing, commands and custom memory. |
| [Application note AN0105](https://github.com/janhavelka/EE871-E2/blob/main/docs/E2_interface_utilising_AN0105.pdf) | Vendor master examples and device-specific communication exceptions. |
| [CO2 application note AN1611-1](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_E2_CO2_interface_AN1611-1.pdf) | CO2 values, triggering, intervals, flash timing and power modes. |
| [EE871 E2 addendum](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_E2_interface_addendum.pdf) | EE871 identity, supported fields and electrical/timing requirements. |
| [EE871 digital interface user guide](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_digital_interface_user_guide.pdf) | Wired product variants, connector, supply and range. |

Use the product-specific E2 sources when they qualify the generic protocol.
Confirm the ordered probe variant; Modbus and EE240 wireless-system facts do
not define this driver's E2 contract. Search the PDFs directly and check the
original diagrams and tables when a value is ambiguous.

## Documentation maintenance

Keep current instructions in these guides and release changes in the changelog.
Record hardware observations in the validation matrix with the exact source,
firmware identity, measured results, failures and untested scenarios.

Keep completed prompts and audit reports in Git history. Earlier documents
remain available in the [reference archive](https://github.com/janhavelka/EE871-E2/tree/22d1299f039e512bd1f8230b5f95f51271124a48/docs),
[October archive](https://github.com/janhavelka/EE871-E2/tree/795f9708754300c6c3f0782998291cfa095e8e40/docs)
and [December archive](https://github.com/janhavelka/EE871-E2/tree/613386caa8e9535b66a249841d24aebaba7d8468/docs).

Generated Doxygen output and local test captures are not maintained source
documents. Keep lasting usage and compatibility contracts in the README,
public headers and guides above.
