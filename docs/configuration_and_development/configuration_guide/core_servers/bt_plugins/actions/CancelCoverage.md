# CancelCoverage { #cancel-coverage }

Used to cancel the goals given to the complete coverage action server. The server address can be remapped using the `server_name` input port.

## Input Ports

### **`server_name`**

Type: `string` Default: `N/A`

:   Action server name to cancel the coverage server. If not specified, `compute_coverage_path` is used.

### **`server_timeout`**

Type: `chrono::milliseconds` Default: `N/A`

:   Action server timeout (ms). If not provided, uses the BT Navigator's `default_server_timeout` parameter value.

## Example

```xml
<CancelCoverage server_timeout="10"/>
```
